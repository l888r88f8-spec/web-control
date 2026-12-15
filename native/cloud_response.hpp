#pragma once

#include <cstdint>
#include <string>

#include <nlohmann/json.hpp>

#include <vector>

namespace web_control
{
std::string cloud_response(const nlohmann::json & header, const std::vector<float> & positions,
  const std::vector<float> * colors);

// Encodes a terrain triangle mesh as compact 16 B/cell "cells" payload when regular,
// automatically falling back to standard float32 "triangles" otherwise.
std::string terrain_cloud_response(nlohmann::json header, const std::vector<float> & positions,
  const std::vector<float> & colors);

}
