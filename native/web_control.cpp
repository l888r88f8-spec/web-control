#include "catalog.hpp"
#include "cloud_response.hpp"
#include "diagnostics.hpp"
#include "dual_control.hpp"
#include "managed_processes.hpp"
#include "robot_control.hpp"
#include "scene.hpp"
#include "system_status.hpp"
#include "tf_tree.hpp"
#include "wall_clock.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ament_index_cpp/get_package_prefix.hpp>
#include <interface/srv/save_map_options.hpp>
#ifdef WEB_CONTROL_HAS_LIO_SAM
#include <lio_sam_hesai/srv/save_map_options.hpp>
#endif
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <std_msgs/msg/string.hpp>

#include <atomic>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <deque>
#include <filesystem>
#include <fstream>
#include <fcntl.h>
#include <regex>
#include <set>
#include <stdexcept>
#include <sys/wait.h>
#include <thread>
#include <tuple>
#include <unistd.h>

namespace web_control
{
namespace
{
namespace fs = std::filesystem;
using nlohmann::json;
using namespace std::chrono_literals;
using GetParameters = rcl_interfaces::srv::GetParameters;

std::string find_offline_grid_builder()
{
  try {
    const fs::path candidate =
      fs::path(ament_index_cpp::get_package_prefix("grid_global_planner")) /
      "lib" / "grid_global_planner" / "build_offline_grid_map";
    std::error_code ec;
    if (fs::is_regular_file(candidate, ec) && ::access(candidate.c_str(), X_OK) == 0) {
      return candidate.string();
    }
  } catch (const std::exception &) {
  }
  return {};
}

bool run_offline_grid_builder(const std::string & map_dir, std::string * detail)
{
  const std::string binary = find_offline_grid_builder();
  if (binary.empty()) {
    if (detail) {
      *detail = "build_offline_grid_map executable not found";
    }
    return false;
  }
  const fs::path ground_pcd = fs::path(map_dir) / "GroundMap.pcd";
  std::error_code ec;
  if (!fs::is_regular_file(ground_pcd, ec)) {
    if (detail) {
      *detail = "GroundMap.pcd not found in " + map_dir;
    }
    return false;
  }

  const pid_t pid = ::fork();
  if (pid < 0) {
    if (detail) {
      *detail = "fork failed while launching build_offline_grid_map";
    }
    return false;
  }
  if (pid == 0) {
    const int devnull = ::open("/dev/null", O_WRONLY);
    if (devnull >= 0) {
      ::dup2(devnull, STDOUT_FILENO);
      ::dup2(devnull, STDERR_FILENO);
      ::close(devnull);
    }
    std::vector<std::string> args = {
      binary,
      "--map-dir", map_dir,
      "--layer-gap", "1.0",
      "--zero-config-hash",
    };
    std::vector<char *> argv;
    argv.reserve(args.size() + 1);
    for (auto & arg : args) {
      argv.push_back(arg.data());
    }
    argv.push_back(nullptr);
    ::execv(binary.c_str(), argv.data());
    ::_exit(127);
  }

  int status = 0;
  while (::waitpid(pid, &status, 0) < 0) {
    if (errno != EINTR) {
      if (detail) {
        *detail = "waitpid failed for build_offline_grid_map";
      }
      return false;
    }
  }
  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    if (detail) {
      *detail = "build_offline_grid_map exited with code " +
        std::to_string(WIFEXITED(status) ? WEXITSTATUS(status) : -1);
    }
    return false;
  }
  const fs::path out_bin = fs::path(map_dir) / "GridMap.bin";
  if (!fs::is_regular_file(out_bin, ec) || fs::file_size(out_bin, ec) == 0) {
    if (detail) {
      *detail = "build_offline_grid_map finished without creating GridMap.bin";
    }
    return false;
  }
  return true;
}

template<typename Service>
void configure_save_map_client(
  rclcpp::Node & node, CatalogConfig & config, const std::string & service,
  bool supports_tiled_map, const std::string & export_grid_map_topic)
{
  const auto client = node.create_client<Service>(service);
  std::vector<rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> export_grid_pubs;
  if (!export_grid_map_topic.empty()) {
    export_grid_pubs.push_back(node.create_publisher<std_msgs::msg::String>(
      export_grid_map_topic, rclcpp::QoS(10).reliable()));
  }
  for (const std::string & fallback_topic :
    {std::string("/ackermann/grid_global_planner/export_grid_map"),
     std::string("/diff_drive/grid_global_planner/export_grid_map")})
  {
    if (export_grid_map_topic != fallback_topic) {
      export_grid_pubs.push_back(node.create_publisher<std_msgs::msg::String>(
        fallback_topic, rclcpp::QoS(10).reliable()));
    }
  }
  const auto logger = node.get_logger();
  config.save_map_available = [client]() {
      const bool ready = client->service_is_ready();
      if (!ready) {
        client->prune_pending_requests();
      }
      return ready;
    };
  config.save_map = [client, supports_tiled_map, export_grid_pubs, logger](
    const SaveMapRequest & data, CatalogConfig::SaveMapCompletion done)
    {
      if (!client->service_is_ready()) {
        throw std::runtime_error("save map service unavailable");
      }
      auto request = std::make_shared<typename Service::Request>();
      request->destination = data.destination;
      request->resolution = data.resolution;
      request->ground_resolution = data.ground_resolution;
      request->save_ground_map = true;
      request->save_tiled_map = supports_tiled_map && data.save_tiled_map;
      const std::string destination = data.destination;
      client->async_send_request(request,
        [done = std::move(done), export_grid_pubs, logger, destination](
          typename rclcpp::Client<Service>::SharedFuture future) {
          try {
            const auto reply = future.get();
            std::string message = reply->message;
            if (!reply->success) {
              done(false, std::move(message));
              return;
            }

            const fs::path grid_bin_path = fs::path(destination) / "GridMap.bin";
            const fs::path grid_mesh_path = fs::path(destination) / "GridMapMesh.wcb1";
            std::error_code ec;
            const bool existed_before = fs::is_regular_file(grid_bin_path, ec);
            const auto mtime_before = existed_before ?
              fs::last_write_time(grid_bin_path, ec) : fs::file_time_type{};

            bool triggered_online = false;
            for (const auto & pub : export_grid_pubs) {
              if (pub && pub->get_subscription_count() > 0) {
                std_msgs::msg::String export_msg;
                export_msg.data = grid_bin_path.string();
                pub->publish(export_msg);
                RCLCPP_INFO(
                  logger, "Triggered online GridMap export to %s via %s",
                  export_msg.data.c_str(), pub->get_topic_name());
                triggered_online = true;
                break;
              }
            }

            // Wait off the ROS executor thread until GridMap.bin and GridMapMesh.wcb1
            // are written on disk, falling back to offline build_offline_grid_map whenever
            // grid_global_planner is not running or times out.
            std::thread(
              [done, logger, destination, grid_bin_path, grid_mesh_path,
              existed_before, mtime_before, triggered_online,
              message = std::move(message)]() mutable {
                auto append_note = [&](const std::string & note) {
                    if (!message.empty()) {
                      message += "; ";
                    }
                    message += note;
                  };

                bool grid_ready = false;
                if (triggered_online) {
                  const auto deadline =
                    std::chrono::steady_clock::now() + std::chrono::seconds(10);
                  std::uintmax_t prev_bin = 0;
                  std::uintmax_t prev_mesh = 0;
                  int stable = 0;
                  while (std::chrono::steady_clock::now() < deadline) {
                    std::error_code check_ec;
                    const bool has_bin = fs::is_regular_file(grid_bin_path, check_ec) &&
                      fs::file_size(grid_bin_path, check_ec) > 0;
                    const bool has_mesh = fs::is_regular_file(grid_mesh_path, check_ec) &&
                      fs::file_size(grid_mesh_path, check_ec) > 0;
                    if (has_bin && has_mesh) {
                      const auto mtime_now = fs::last_write_time(grid_bin_path, check_ec);
                      if (!check_ec && (!existed_before || mtime_now > mtime_before)) {
                        const auto bin_sz = fs::file_size(grid_bin_path, check_ec);
                        const auto mesh_sz = fs::file_size(grid_mesh_path, check_ec);
                        if (bin_sz == prev_bin && mesh_sz == prev_mesh) {
                          if (++stable >= 2) {
                            grid_ready = true;
                            break;
                          }
                        } else {
                          stable = 0;
                          prev_bin = bin_sz;
                          prev_mesh = mesh_sz;
                        }
                      }
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(80));
                  }
                  if (grid_ready) {
                    append_note("GridMap.bin + GridMapMesh.wcb1 exported");
                    done(true, std::move(message));
                    return;
                  }
                  RCLCPP_WARN(
                    logger,
                    "Online GridMap export to %s timed out; falling back to offline builder.",
                    grid_bin_path.c_str());
                }

                std::string offline_err;
                if (run_offline_grid_builder(destination, &offline_err)) {
                  RCLCPP_INFO(
                    logger, "Built offline GridMap.bin in %s", destination.c_str());
                  append_note("GridMap.bin built offline");
                } else {
                  RCLCPP_WARN(
                    logger, "GridMap.bin export failed for %s: %s",
                    destination.c_str(), offline_err.c_str());
                  append_note("warning: GridMap.bin not exported (" + offline_err + ")");
                }
                done(true, std::move(message));
              }).detach();
          } catch (const std::exception & error) {
            done(false, error.what());
          }
        });
    };
}

rclcpp::NodeOptions unified_fleet_options()
{
  rclcpp::NodeOptions options;
  // Unified distributed fleet mode: blank single-vehicle navigation/localization topics
  // (managed per-vehicle inside DualControl) and keep mapping_*/exploration_* for the
  // unified M02/M03 Cooperative Mapping/Exploration tab.
  for (const auto * parameter : {"global_map_topic", "local_map_topic", "current_lidar_topic",
      "mapcloud_topic", "mapground_topic", "obstacle_topic", "grid_terrain_topic",
      "gpu_ground_topic", "odom_topic", "path_topics",
      "probe_trajectory_topic"})
  {
    options.append_parameter_override(parameter, std::string{});
  }
  options.append_parameter_override("diagnostics_imu_topic", std::string("/web_control/unused_imu"));
  options.append_parameter_override("teleop_cmd_vel_topic", std::string("/web_control/unused_cmd_vel"));
  return options;
}

std::string content_type(const fs::path & file)
{
  static const std::map<std::string, std::string> types{
    {".html", "text/html; charset=utf-8"}, {".js", "application/javascript; charset=utf-8"},
    {".css", "text/css; charset=utf-8"}, {".json", "application/json"},
    {".svg", "image/svg+xml"}, {".png", "image/png"}, {".jpg", "image/jpeg"},
    {".ico", "image/x-icon"}, {".woff2", "font/woff2"}};
  const auto found = types.find(file.extension().string());
  return found == types.end() ? "application/octet-stream" : found->second;
}

HttpResponse problem(unsigned status, std::string message)
{
  return HttpResponse::json({{"ok", false}, {"message", std::move(message)}}, status);
}

HttpResponse static_file(const fs::path & root, const std::string & uri)
{
  const auto requested = uri == "/" ? "index.html" : uri.substr(1);
  std::error_code error;
  const auto resolved = fs::canonical(root / requested, error);
  if (error || root.empty() || !fs::is_regular_file(resolved, error)) {
    return problem(404, "file not found");
  }
  const auto relative = resolved.lexically_relative(root);
  if (relative.empty() || *relative.begin() == "..") {
    return problem(404, "file not found");
  }
  const int descriptor = ::open(resolved.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
  if (descriptor < 0) {
    return problem(404, "file not found");
  }
  struct Close
  {
    int descriptor;
    ~Close() {::close(descriptor);}
  } close{descriptor};
  return HttpResponse::file(descriptor, content_type(resolved));
}

std::string default_static_directory()
{
  try {
    const auto installation = fs::path(ament_index_cpp::get_package_share_directory("web_control")) /
      "static";
    if (fs::is_directory(installation)) {
      // ament's symlink install can link individual assets back to the build
      // source tree. Recognize that known tree without allowing arbitrary
      // symlink targets outside the selected static root.
      std::error_code index_error;
      const auto index = fs::canonical(installation / "index.html", index_error);
      std::error_code source_error;
      const auto source = fs::canonical(WEB_CONTROL_STATIC_DIR, source_error);
      if (!index_error && !source_error && index == source / "index.html") {
        return source.string();
      }
      return installation.string();
    }
  } catch (const ament_index_cpp::PackageNotFoundError &) {
  }
  return WEB_CONTROL_STATIC_DIR;
}

std::optional<fs::path> resolve_inside(const fs::path & root, const fs::path & relative_or_subpath)
{
  if (root.empty() || relative_or_subpath.empty() || relative_or_subpath.is_absolute()) {
    return std::nullopt;
  }
  std::error_code error;
  const auto canonical_root = fs::canonical(root, error);
  if (error) {
    return std::nullopt;
  }
  const auto canonical_target = fs::canonical(canonical_root / relative_or_subpath, error);
  if (error || !fs::is_regular_file(canonical_target, error)) {
    return std::nullopt;
  }
  const auto rel = canonical_target.lexically_relative(canonical_root);
  if (rel.empty() || *rel.begin() == "..") {
    return std::nullopt;
  }
  return canonical_target;
}

std::optional<std::string> read_limited_text(const fs::path & file, std::size_t max_bytes = 4 * 1024 * 1024)
{
  std::ifstream stream(file, std::ios::binary | std::ios::ate);
  if (!stream) {
    return std::nullopt;
  }
  const auto size = stream.tellg();
  if (size < 0 || static_cast<std::size_t>(size) > max_bytes) {
    return std::nullopt;
  }
  std::string content(static_cast<std::size_t>(size), '\0');
  stream.seekg(0, std::ios::beg);
  if (!content.empty() && !stream.read(content.data(), static_cast<std::streamsize>(content.size()))) {
    return std::nullopt;
  }
  return content;
}

HttpResponse mujoco_scene_response(const MapSelection & selection)
{
  const auto map_name = selection.name.value_or("");
  if (!selection.entry) {
    return HttpResponse::json({{"available", false}, {"map", map_name}});
  }
  const auto map_dir = selection.entry->global_map_path.parent_path();
  json transform = {
    {"x", 0.0}, {"y", 0.0}, {"z", 0.0},
    {"roll", 0.0}, {"pitch", 0.0}, {"yaw", 0.0}};
  std::string xml_filename;
  if (const auto meta_path = resolve_inside(map_dir, "scene_meta.json")) {
    if (const auto raw = read_limited_text(*meta_path, 256 * 1024)) {
      const auto meta = json::parse(*raw, nullptr, false);
      if (!meta.is_discarded() && meta.is_object()) {
        if (meta.contains("xml") && meta["xml"].is_string()) {
          xml_filename = meta["xml"].get<std::string>();
        }
        if (meta.contains("transform") && meta["transform"].is_object()) {
          const auto & tf = meta["transform"];
          for (const auto * key : {"x", "y", "z", "roll", "pitch", "yaw"}) {
            if (tf.contains(key) && tf[key].is_number()) {
              const double value = tf[key].get<double>();
              if (std::isfinite(value)) {
                transform[key] = value;
              }
            }
          }
        }
      }
    }
  }
  if (xml_filename.empty()) {
    if (resolve_inside(map_dir, "scene.xml")) {
      xml_filename = "scene.xml";
    } else {
      std::vector<std::string> candidates;
      std::error_code error;
      for (const auto & entry : fs::directory_iterator(map_dir, error)) {
        if (!error && entry.is_regular_file(error) && entry.path().extension() == ".xml") {
          candidates.push_back(entry.path().filename().string());
        }
      }
      std::sort(candidates.begin(), candidates.end());
      for (const auto & name : candidates) {
        if (name.find("scene") != std::string::npos ||
          name.find("slope") != std::string::npos ||
          name.find("world") != std::string::npos)
        {
          xml_filename = name;
          break;
        }
      }
      if (xml_filename.empty() && !candidates.empty()) {
        xml_filename = candidates.front();
      }
    }
  }
  const auto xml_path = resolve_inside(map_dir, xml_filename);
  if (!xml_path) {
    return HttpResponse::json({{"available", false}, {"map", map_name}});
  }
  const auto xml_content = read_limited_text(*xml_path);
  if (!xml_content) {
    return HttpResponse::json({{"available", false}, {"map", map_name}});
  }
  json includes = json::object();
  std::set<fs::path> visited{*xml_path};
  std::deque<std::tuple<fs::path, std::string, int>> pending;
  pending.emplace_back(xml_path->parent_path(), *xml_content, 0);
  const std::regex include_re(R"(<include\b[^>]*\bfile\s*=\s*["']([^"']+)["'])");
  std::error_code canonical_err;
  const auto canonical_root = fs::canonical(map_dir, canonical_err);
  while (!pending.empty() && !canonical_err) {
    const auto [parent_dir, text, depth] = std::move(pending.front());
    pending.pop_front();
    if (depth >= 2) {
      continue;
    }
    for (std::sregex_iterator it(text.begin(), text.end(), include_re), end; it != end; ++it) {
      const std::string rel_attr = (*it)[1].str();
      if (rel_attr.empty() || fs::path(rel_attr).is_absolute()) {
        continue;
      }
      const auto rel_to_root = (parent_dir / rel_attr).lexically_relative(canonical_root);
      const auto inc_path = resolve_inside(canonical_root, rel_to_root);
      if (!inc_path || !visited.insert(*inc_path).second) {
        continue;
      }
      if (const auto inc_text = read_limited_text(*inc_path)) {
        includes[rel_attr] = *inc_text;
        pending.emplace_back(inc_path->parent_path(), *inc_text, depth + 1);
      }
    }
  }
  return HttpResponse::json({
    {"available", true},
    {"map", map_name},
    {"xml_name", xml_filename},
    {"xml", *xml_content},
    {"includes", std::move(includes)},
    {"transform", std::move(transform)}});
}

HttpResponse offline_grid_terrain_response(const MapSelection & selection)
{
  if (selection.entry && !selection.entry->global_map_path.empty()) {
    const auto mesh_path = selection.entry->global_map_path.parent_path() / "GridMapMesh.wcb1";
    std::error_code ec;
    if (fs::is_regular_file(mesh_path, ec)) {
      std::ifstream in(mesh_path, std::ios::binary);
      if (in) {
        auto buffer = std::make_shared<std::string>(
          std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        if (buffer->size() >= 8 && buffer->compare(0, 4, "WCB1") == 0) {
          return HttpResponse::bytes(std::move(buffer), "application/octet-stream");
        }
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

std::int64_t integer_query(const Query & query, const std::string & key, std::int64_t fallback)
{
  const auto & value = query_value(query, key);
  if (value.empty()) {
    return fallback;
  }
  std::size_t length;
  try {
    const auto number = std::stoll(value, &length);
    if (length == value.size()) {
      return number;
    }
  } catch (const std::logic_error &) {
  }
  throw std::invalid_argument("invalid integer parameter: " + key);
}

class WebControlNative final : public rclcpp::Node
{
public:
  WebControlNative()
  : Node("web_control", unified_fleet_options()),
    vehicle_session_(std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())),
    tf_(*this), scene_(*this, tf_), robot_(*this, false)
  {
    const auto host = declare_parameter<std::string>("host", "0.0.0.0");
    const auto port = declare_parameter<int>("port", 8080);
    const auto preview = declare_parameter<int>("preview_port", 0);
    if (port < 0 || port > 65535 || preview < 0 || preview > 65535) {
      throw std::invalid_argument("HTTP port must be in the range 0-65535");
    }
    std::error_code error;
    static_dir_ = fs::canonical(
      declare_parameter<std::string>("static_directory", default_static_directory()), error);
    ManagedProcessConfig managed_config;
    for (auto & [name, launch] : managed_config.launches) {
      launch.package = declare_parameter(name + "_launch_package", launch.package);
      launch.file = declare_parameter(name + "_launch_file", launch.file);
      launch.args = declare_parameter(name + "_launch_args", launch.args);
    }
    mapping_supports_tiled_map_ = false;
    localization_global_only_ = true;
    managed_config.max_lines = static_cast<std::size_t>(
      std::max<std::int64_t>(1, declare_parameter("managed_log_lines", 400)));
    managed_config.log_directory = managed_log_directory(
      declare_parameter<std::string>("managed_log_dir", ""));
    const auto save_map_service = declare_parameter<std::string>(
      "save_map_service", "/coop_map/save_maps");
    const auto export_grid_map_topic = declare_parameter<std::string>(
      "export_grid_map_topic", "/ackermann/grid_global_planner/export_grid_map");
    CatalogConfig catalog_config;
    catalog_config.clock = []() {return wall_time();};
    catalog_config.recording_root = declare_parameter<std::string>("recording_root", "/");
    catalog_config.map_root = declare_parameter<std::string>("map_root", "");
    catalog_config.selection_path = declare_parameter<std::string>("map_selection_path", "");
    catalog_config.localization_global_only = localization_global_only_;
    catalog_config.topics = [this]() {
        const auto topics = get_topic_names_and_types();
        return CatalogConfig::TopicGraph(topics.begin(), topics.end());
      };
    catalog_config.managed_running = [this](const auto & target) {
        if (target == "coop_mapping") {
          return processes_ && processes_->running("coop_mapping");
        }
        return dual_->target_running(target);
      };
    catalog_config.map_selected = [this](const MapSelection & selection, bool has_name) {
        if (has_name) {
          scene_.clear("selection");
          dual_->clear_tracks();
          robot_.clear_action_status();
          if (selection.name) {
            robot_.map_selected(*selection.name);
          }
        }
      };
    if (!save_map_service.empty()) {
      configure_save_map_client<interface::srv::SaveMapOptions>(
        *this, catalog_config, save_map_service, mapping_supports_tiled_map_,
        export_grid_map_topic);
    }

    catalog_ = std::make_unique<Catalog>(std::move(catalog_config));
    dual_ = std::make_unique<DualControl>(*this, tf_);
    scene_.set_active_mapping_robot_provider([this]() {return dual_->active_mapping_robot();});
    diagnostics_ = std::make_unique<Diagnostics>(*this, managed_config.log_directory,
        catalog_->topic_logging_enabled());
    ManagedProcessHooks hooks;
    hooks.now = []() {return wall_time();};
    hooks.map_arguments = [this](const std::string & target) {return launch_arguments(target);};
    hooks.on_exit = [this](const std::string & target) {
        if (target == "coop_mapping") {
          scene_.clear("mapping");
        }
      };
    hooks.diagnostics_session = [this]() {return diagnostics_->session();};
    processes_ = std::make_unique<ManagedProcesses>(std::move(managed_config), std::move(hooks));
    dual_->set_coop_mapping_hook([this](bool ensure_running) {
      if (!processes_) {
        return;
      }
      if (ensure_running) {
        if (!processes_->running("coop_mapping")) {
          try {
            processes_->start("coop_mapping");
            RCLCPP_INFO(get_logger(), "Started central M02/M03 coop_mapping stack");
          } catch (const std::exception & ex) {
            RCLCPP_ERROR(get_logger(), "Failed to start coop_mapping: %s", ex.what());
          }
        }
      } else {
        if (processes_->running("coop_mapping")) {
          try {
            processes_->stop("coop_mapping");
            RCLCPP_INFO(get_logger(), "Stopped central M02/M03 coop_mapping stack");
          } catch (const std::exception & ex) {
            RCLCPP_ERROR(get_logger(), "Failed to stop coop_mapping: %s", ex.what());
          }
        }
      }
    });
    configure_perception_window();
    if (preview != 0 || port != 0) {
      const auto chosen_port = preview ? static_cast<std::uint16_t>(preview) : static_cast<std::uint16_t>(port);
      auto address = preview ? std::string("127.0.0.1") : host;
      http_ = std::make_unique<HttpServer>(address, chosen_port,
          [this](HttpRequest request) {return route(std::move(request));},
          std::chrono::duration<double>(get_parameter("teleop_command_timeout").as_double()));
      RCLCPP_INFO(get_logger(), "Web control serving %s on %s:%u (unified fleet mode)",
        static_dir_.c_str(), address.c_str(), chosen_port);
    }
  }

  const rclcpp::CallbackGroup::SharedPtr & cloud_group() const {return scene_.cloud_group();}
  void attach_dual(rclcpp::Executor & executor)
  {
    dual_->attach(executor);
  }

  void stop()
  {
    stopping_ = true;
    robot_.shutdown();
    dual_->shutdown();
    http_.reset();
    processes_->shutdown();
    catalog_.reset();
  }

  void finish_diagnostics()
  {
    diagnostics_->shutdown();
  }

private:
  json vehicle_status() const
  {
    return {{"active", "dual"}, {"unified", true}, {"session", vehicle_session_},
      {"available", false}, {"blocked_reason", ""},
      {"unavailable_targets", json::array()}};
  }

  ManagedLaunchArguments launch_arguments(const std::string & target)
  {
    const auto use_sim = get_parameter("use_sim_time").as_bool() ? "true" : "false";
    if (target == "coop_mapping") {
      return {{"use_sim", use_sim}};
    }
    return {};
  }

  void configure_perception_window()
  {
    const auto name = declare_parameter<std::string>(
      "perception_window_service", "/local_planner/get_parameters");
    const auto period = declare_parameter("perception_window_refresh_sec", 5.0);
    if (name.empty() || !std::isfinite(period) || period <= 0) {
      return;
    }
    perception_client_ = create_client<GetParameters>(name);
    perception_timer_ = create_wall_timer(std::chrono::duration<double>(period), [this]() {
      if (!perception_client_->service_is_ready()) {
        set_perception_window({{"available", false}});
        return;
      }
      if (perception_pending_) {
        return;
      }
      auto request = std::make_shared<GetParameters::Request>();
      request->names = {"perception_window_size", "min_obstacle_height", "marking_height", "robot_base_frame"};
      perception_pending_ = true;
      try {
        perception_client_->async_send_request(request, [this](rclcpp::Client<GetParameters>::SharedFuture future) {
          perception_pending_ = false;
          json result{{"available", false}};
          try {
            const auto & values = future.get()->values;
            if (values.size() == 4 &&
              values[0].type == 3 && values[1].type == 3 && values[2].type == 3)
            {
              const auto size = values[0].double_value;
              const auto low = values[1].double_value;
              const auto high = values[2].double_value;
              if (std::isfinite(size) && size > 0 && std::isfinite(low) &&
                std::isfinite(high) && low <= high)
              {
                result = {{"available", true}, {"window", size}, {"min_height", low},
                  {"max_height", high}, {"frame", values[3].string_value.empty() ?
                    "base_link" : values[3].string_value}};
              }
            }
          } catch (const std::exception &) {
          }
          set_perception_window(std::move(result));
        });
      } catch (const std::exception &) {
        perception_pending_ = false;
        set_perception_window({{"available", false}});
      }
    });
  }

  void set_perception_window(json status)
  {
    status["updated"] = wall_time();
    std::lock_guard<std::mutex> lock(perception_mutex_);
    perception_ = std::move(status);
  }

  HttpResponse route(HttpRequest request)
  {
    if (stopping_) {
      return problem(503, "web control is shutting down");
    }
    if (request.path.empty() || request.path.front() != '/') {
      return problem(400, "invalid request path");
    }
    if (request.method == "POST" && !request.origin.empty() &&
      request.origin != "http://" + request.host &&
      request.origin != "https://" + request.host)
    {
      return problem(403, "cross-origin cooperative control request");
    }
    const bool controls_coop = request.method == "POST" && request.path != "/api/viewer";
    if (controls_coop && !request.vehicle_session.empty() &&
      request.vehicle_session != vehicle_session_)
    {
      return problem(409, "会话已过期，请刷新页面");
    }
    if (request.path == "/api/managed/start" || request.path == "/api/managed/stop") {
      return problem(409, "已统一为车队协同模式，请通过 /api/coop/process 启停");
    }
    if (request.method == "POST" && request.path == "/api/maps/select" &&
      (dual_->map_in_use() || dual_->busy()))
    {
      return problem(409, "请先停止车辆定位、导航、建图与探索，再更换地图");
    }
    if (auto response = dual_->route(request, catalog_->selection())) {
      if (request.method == "POST" && request.path == "/api/coop/process" &&
        response->status == 200 && request.body.is_object())
      {
        const auto target = request.body.value("target", std::string{});
        const auto action = request.body.value("action", std::string{});
        if (target == "mapping" && action == "stop" && !dual_->target_running("mapping")) {
          scene_.clear("mapping");
        } else if (target == "exploration" && (action == "stop" || action == "restart")) {
          scene_.clear("exploration");
        }
      }
      return std::move(*response);
    }
    if (auto response = scene_.route(request)) {
      return std::move(*response);
    }
    const auto & path = request.path;
    if (request.method == "GET") {
      if (path == "/api/vehicle") {
        return HttpResponse::json(vehicle_status());
      }
      if (path == "/api/map/mujoco_scene") {
        return mujoco_scene_response(catalog_->selection());
      }
      if (path == "/api/map/grid_terrain") {
        return offline_grid_terrain_response(catalog_->selection());
      }
      if (path == "/api/state") {
        const auto planner = catalog_->navigation_planner();
        auto response = scene_.state(false, planner);
        response.update(robot_.status(catalog_->selection().name));
        response["navigation_planner"] = planner;
        response["exploration_planner"] = catalog_->exploration_planner();
        response["vehicle"] = vehicle_status();
        const auto selected = catalog_->selection().name;
        response["selected_map"] = selected.value_or("");
        response.update(dual_->state(query_value(request.query, "robot"), selected));
        response["coop_map"] = selected.value_or("");
        std::lock_guard<std::mutex> lock(perception_mutex_);
        response["perception_window"] = perception_;
        return HttpResponse::json(std::move(response));
      }
      if (path == "/api/mapping/state") {
        auto response = scene_.state(true);
        response["save_map"] = catalog_->save_map_status();
        response["save_map"]["supports_tiled_map"] = mapping_supports_tiled_map_;
        response["recording"] = catalog_->recording_status();
        response["mapping_running"] = dual_->target_running("mapping");
        response["coop_mapping_running"] = processes_ && processes_->running("coop_mapping");
        response["active_mapping_robot"] = dual_->active_mapping_robot();
        response["exploration"]["running"] = dual_->target_running("exploration");
        response["exploration_planner"] = catalog_->exploration_planner();
        response.update(dual_->mapping_state());
        return HttpResponse::json(std::move(response));
      }
      if (path == "/api/tf") {
        return HttpResponse::json(tf_.snapshot());
      }
      if (path == "/api/system") {
        return HttpResponse::json(system_.snapshot(wall_time()));
      }
      if (path == "/api/diagnostics") {
        return HttpResponse::json(diagnostics_->snapshot());
      }
      if (path == "/api/logs" || path.compare(0, 10, "/api/logs/") == 0) {
        return logs(request);
      }
      if (path.compare(0, 5, "/api/") != 0) {
        return static_file(static_dir_, path);
      }
    } else if (request.method == "POST") {
      if (!request.body.is_object()) {
        throw std::invalid_argument("request must be a JSON object");
      }
      std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
      if (path == "/api/vehicle") {
        return HttpResponse::json(vehicle_status());
      }
      if (path == "/api/diagnostics/logging") {
        bool enabled;
        try {
          enabled = catalog_->set_topic_logging_enabled(request.body);
        } catch (const std::runtime_error & error) {
          return problem(503, error.what());
        }
        diagnostics_->set_logging(enabled);
        auto response = diagnostics_->snapshot();
        response["message"] = enabled ? "topic logging enabled" : "topic logging disabled";
        return HttpResponse::json(std::move(response));
      }
      if (path == "/api/viewer") {
        if (auto response = robot_.route(path, request.body, std::nullopt)) {
          return HttpResponse::json(std::move(response->body), response->status);
        }
      }
      return catalog_route(request);
    } else {
      return problem(405, "method not allowed");
    }
    return catalog_route(request);
  }

  HttpResponse catalog_route(const HttpRequest & request)
  {
    if (auto response = catalog_->route(request.method, request.path,
        query_value(request.query, "path"), request.body))
    {
      return HttpResponse::json(std::move(response->body), response->status);
    }
    return problem(404, "unknown endpoint");
  }

  HttpResponse logs(const HttpRequest & request)
  {
    try {
      if (request.path == "/api/logs") {
        std::map<std::string, std::int64_t> cursors;
        for (const auto target : managed_targets) {
          cursors.emplace(target, integer_query(request.query, target, 0));
        }
        return HttpResponse::json(processes_->terminal_logs(cursors));
      }
      const auto & target = query_value(request.query, "target");
      const auto & session = query_value(request.query, "session");
      if (request.path == "/api/logs/sessions") {
        return HttpResponse::json(processes_->saved_logs(target));
      }
      if (request.path == "/api/logs/tail") {
        auto [body, truncated] = processes_->saved_log_tail(
          target, session, integer_query(request.query, "max_bytes", 262144));
        auto response = HttpResponse::bytes(
          std::make_shared<const std::string>(std::move(body)), "text/plain; charset=utf-8");
        response.headers.emplace("X-Log-Truncated", truncated ? "1" : "0");
        return response;
      }
      if (request.path == "/api/logs/download") {
        auto file = processes_->open_saved_log(target, session);
        auto response = HttpResponse::file(file.fd, "text/plain; charset=utf-8");
        response.headers.emplace("Content-Disposition", "attachment; filename=\"" + file.name + "\"");
        return response;
      }
    } catch (const ManagedLogMissing & error) {
      return problem(404, error.what());
    } catch (const ManagedLogError & error) {
      return problem(503, error.what());
    }
    return problem(404, "unknown endpoint");
  }

  const std::string vehicle_session_;
  TfTree tf_;
  Scene scene_;
  std::atomic_bool stopping_{false};
  RobotControl robot_;
  std::unique_ptr<DualControl> dual_;
  SystemStatus system_;
  fs::path static_dir_;
  std::mutex lifecycle_mutex_;
  std::mutex perception_mutex_;
  json perception_{{"available", false}, {"updated", 0.0}};
  bool perception_pending_ = false;
  bool mapping_supports_tiled_map_ = false;
  bool localization_global_only_ = true;
  rclcpp::Client<GetParameters>::SharedPtr perception_client_;
  rclcpp::TimerBase::SharedPtr perception_timer_;
  std::unique_ptr<Catalog> catalog_;
  std::unique_ptr<Diagnostics> diagnostics_;
  std::unique_ptr<ManagedProcesses> processes_;
  std::unique_ptr<HttpServer> http_;
};

bool run_unified_fleet(const sigset_t & signals)
{
  auto node = std::make_shared<WebControlNative>();
  rclcpp::executors::MultiThreadedExecutor state_executor(rclcpp::ExecutorOptions(), 2);
  rclcpp::executors::SingleThreadedExecutor cloud_executor;
  state_executor.add_node(node);
  node->attach_dual(state_executor);
  cloud_executor.add_callback_group(node->cloud_group(), node->get_node_base_interface());
  std::atomic_bool executor_failed{false};
  const auto spin = [&](rclcpp::Executor & executor) {
      try {
        executor.spin();
      } catch (const std::exception & error) {
        RCLCPP_ERROR(node->get_logger(), "executor failed: %s", error.what());
        executor_failed = true;
      } catch (...) {
        RCLCPP_ERROR(node->get_logger(), "executor failed");
        executor_failed = true;
      }
    };
  std::thread state_thread;
  std::thread cloud_thread;
  try {
    state_thread = std::thread([&]() {spin(state_executor);});
    cloud_thread = std::thread([&]() {spin(cloud_executor);});
    timespec wait{0, 100000000};
    while (!executor_failed && rclcpp::ok()) {
      if (sigtimedwait(&signals, nullptr, &wait) >= 0) {
        break;
      }
      if (errno != EAGAIN && errno != EINTR) {
        throw std::runtime_error("shutdown signal wait failed");
      }
    }
  } catch (const std::exception & error) {
    executor_failed = true;
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
  }
  try {
    node->stop();
  } catch (const std::exception & error) {
    executor_failed = true;
    RCLCPP_ERROR(node->get_logger(), "shutdown failed: %s", error.what());
  }
  try {
    state_executor.cancel();
    cloud_executor.cancel();
  } catch (const std::exception & error) {
    executor_failed = true;
    RCLCPP_ERROR(node->get_logger(), "executor cancellation failed: %s", error.what());
    rclcpp::shutdown();
  }
  if (state_thread.joinable()) {
    state_thread.join();
  }
  if (cloud_thread.joinable()) {
    cloud_thread.join();
  }
  node->finish_diagnostics();
  return executor_failed.load();
}
}  // namespace
}  // namespace web_control

int main(int argc, char ** argv) try
{
  sigset_t signals;
  sigemptyset(&signals);
  sigaddset(&signals, SIGINT);
  sigaddset(&signals, SIGTERM);
  if (pthread_sigmask(SIG_BLOCK, &signals, nullptr) != 0) {
    throw std::runtime_error("could not configure shutdown signal handler");
  }

  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  const bool failed = web_control::run_unified_fleet(signals);
  rclcpp::shutdown();
  return failed ? 1 : 0;
}
catch (const std::exception & error)
{
  RCLCPP_ERROR(rclcpp::get_logger("web_control"), "%s", error.what());
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 1;
}
