#include "terrain.hpp"

#include <cmath>
#include <limits>

namespace web_control
{
namespace
{
bool valid_coordinate(double value)
{
  return std::isfinite(value) && std::abs(value) <= std::numeric_limits<float>::max();
}

bool valid_position(const geometry_msgs::msg::Point & point)
{
  return valid_coordinate(point.x) && valid_coordinate(point.y) && valid_coordinate(point.z);
}
}  // namespace

TerrainMesh convert_terrain(const visualization_msgs::msg::MarkerArray & message)
{
  using visualization_msgs::msg::Marker;
  TerrainMesh mesh;
  for (const auto & marker : message.markers) {
    if (!marker.header.frame_id.empty()) {
      mesh.frame_id = marker.header.frame_id;
    }
    if (marker.action == Marker::DELETEALL) {
      mesh.positions.clear();
      mesh.colors.clear();
      continue;
    }
    if (marker.action != Marker::ADD || marker.type != Marker::TRIANGLE_LIST ||
      marker.ns != "terrain_cells")
    {
      continue;
    }
    for (std::size_t i = 0; i + 2 < marker.points.size(); i += 3) {
      if (!valid_position(marker.points[i]) || !valid_position(marker.points[i + 1]) ||
        !valid_position(marker.points[i + 2]))
      {
        continue;
      }
      for (std::size_t vertex = i; vertex < i + 3; ++vertex) {
        const auto & point = marker.points[vertex];
        const auto & color = vertex < marker.colors.size() ? marker.colors[vertex] : marker.color;
        mesh.positions.push_back(static_cast<float>(point.x));
        mesh.positions.push_back(static_cast<float>(point.y));
        mesh.positions.push_back(static_cast<float>(point.z));
        mesh.colors.push_back(color.r);
        mesh.colors.push_back(color.g);
        mesh.colors.push_back(color.b);
      }
    }
  }
  return mesh;
}

std::optional<CompactTerrainGrid> pack_terrain_cells(
  const std::vector<float> & positions, const std::vector<float> & colors)
{
  // Each regular grid cell is emitted as 2 CCW triangles (6 vertices = 18 floats):
  // corners {0, 1, 2, 0, 2, 3} -> (x0,y0), (x1,y0), (x1,y1), (x0,y0), (x1,y1), (x0,y1).
  if (positions.empty() || positions.size() != colors.size() || (positions.size() % 18) != 0) {
    return std::nullopt;
  }
  const std::size_t cell_count = positions.size() / 18;

  const double ox = positions[0];
  const double oy = positions[1];
  const double res_x = static_cast<double>(positions[3]) - ox;
  const double res_y = static_cast<double>(positions[7]) - oy;
  if (!std::isfinite(res_x) || !std::isfinite(res_y) ||
    res_x <= 1e-4 || std::abs(res_x - res_y) > 1e-3)
  {
    return std::nullopt;
  }
  const double res = 0.5 * (res_x + res_y);
  const double tol = std::max(1e-3, res * 0.02);

  double z_min = std::numeric_limits<double>::infinity();
  double z_max = -std::numeric_limits<double>::infinity();
  for (std::size_t i = 2; i < positions.size(); i += 3) {
    const double z = positions[i];
    if (!std::isfinite(z)) {
      return std::nullopt;
    }
    if (z < z_min) z_min = z;
    if (z > z_max) z_max = z;
  }
  const double oz = 0.5 * (z_min + z_max);
  constexpr double z_scale = 0.001;  // 1 mm quantization
  if ((z_max - z_min) * 0.5 / z_scale > 32000.0) {
    return std::nullopt;
  }

  CompactTerrainGrid grid;
  grid.origin_x = ox;
  grid.origin_y = oy;
  grid.origin_z = oz;
  grid.resolution = res;
  grid.z_scale = z_scale;
  grid.cells.reserve(cell_count);

  const auto quantize_i16 = [](double v, std::int16_t & out) -> bool {
      if (!std::isfinite(v)) {
        return false;
      }
      const double r = std::round(v);
      if (r < -32767.0 || r > 32767.0) {
        return false;
      }
      out = static_cast<std::int16_t>(r);
      return true;
    };
  const auto to_u8 = [](float c) -> std::uint8_t {
      const float clamped = std::isfinite(c) ? std::max(0.0f, std::min(1.0f, c)) : 0.0f;
      return static_cast<std::uint8_t>(std::lround(clamped * 255.0f));
    };

  for (std::size_t c = 0; c < cell_count; ++c) {
    const std::size_t base = c * 18;
    const double x0 = positions[base + 0];
    const double y0 = positions[base + 1];
    const double z0 = positions[base + 2];
    const double x1 = positions[base + 3];
    const double y1 = positions[base + 4];
    const double z1 = positions[base + 5];
    const double x2 = positions[base + 6];
    const double y2 = positions[base + 7];
    const double z2 = positions[base + 8];
    const double x3 = positions[base + 9];
    const double y3 = positions[base + 10];
    const double z3 = positions[base + 11];
    const double x4 = positions[base + 12];
    const double y4 = positions[base + 13];
    const double z4 = positions[base + 14];
    const double x5 = positions[base + 15];
    const double y5 = positions[base + 16];
    const double z5 = positions[base + 17];

    // Verify quad structure: v3 == v0, v4 == v2, axis-aligned square of size res
    if (std::abs(x3 - x0) > tol || std::abs(y3 - y0) > tol || std::abs(z3 - z0) > tol ||
      std::abs(x4 - x2) > tol || std::abs(y4 - y2) > tol || std::abs(z4 - z2) > tol ||
      std::abs((x1 - x0) - res) > tol || std::abs(y1 - y0) > tol ||
      std::abs((x2 - x0) - res) > tol || std::abs((y2 - y0) - res) > tol ||
      std::abs(x5 - x0) > tol || std::abs((y5 - y0) - res) > tol)
    {
      return std::nullopt;
    }

    const double fx = (x0 - ox) / res;
    const double fy = (y0 - oy) / res;
    if (std::abs(fx - std::round(fx)) > 0.05 || std::abs(fy - std::round(fy)) > 0.05) {
      return std::nullopt;
    }

    // Verify uniform RGB across all 6 vertices of the cell
    const float r0 = colors[base + 0];
    const float g0 = colors[base + 1];
    const float b0 = colors[base + 2];
    for (std::size_t v = 1; v < 6; ++v) {
      if (std::abs(colors[base + v * 3 + 0] - r0) > 0.01f ||
        std::abs(colors[base + v * 3 + 1] - g0) > 0.01f ||
        std::abs(colors[base + v * 3 + 2] - b0) > 0.01f)
      {
        return std::nullopt;
      }
    }

    CompactTerrainCell cell;
    if (!quantize_i16(fx, cell.ix) || !quantize_i16(fy, cell.iy) ||
      !quantize_i16((z0 - oz) / z_scale, cell.dz0) ||
      !quantize_i16((z1 - oz) / z_scale, cell.dz1) ||
      !quantize_i16((z2 - oz) / z_scale, cell.dz2) ||
      !quantize_i16((z5 - oz) / z_scale, cell.dz3))
    {
      return std::nullopt;
    }
    cell.r = to_u8(r0);
    cell.g = to_u8(g0);
    cell.b = to_u8(b0);
    cell.pad = 0;
    grid.cells.push_back(cell);
  }
  return grid;
}
}  // namespace web_control
