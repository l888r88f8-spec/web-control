#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <visualization_msgs/msg/marker_array.hpp>

namespace web_control
{
struct TerrainMesh
{
  std::string frame_id;
  std::vector<float> positions;
  std::vector<float> colors;
};

struct CompactTerrainCell
{
  std::int16_t ix{0};
  std::int16_t iy{0};
  std::int16_t dz0{0};
  std::int16_t dz1{0};
  std::int16_t dz2{0};
  std::int16_t dz3{0};
  std::uint8_t r{0};
  std::uint8_t g{0};
  std::uint8_t b{0};
  std::uint8_t pad{0};
};
static_assert(sizeof(CompactTerrainCell) == 16);

struct CompactTerrainGrid
{
  double origin_x{0.0};
  double origin_y{0.0};
  double origin_z{0.0};
  double resolution{0.2};
  double z_scale{0.001};
  std::vector<CompactTerrainCell> cells;
};

TerrainMesh convert_terrain(const visualization_msgs::msg::MarkerArray & message);

// Packs regular 6-vertex axis-aligned square terrain quads into 16 B/cell records.
// Returns std::nullopt if the mesh is empty or not a regular grid of uniform-color quads.
std::optional<CompactTerrainGrid> pack_terrain_cells(
  const std::vector<float> & positions, const std::vector<float> & colors);
}
