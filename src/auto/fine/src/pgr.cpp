#include "fine/pgr.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace PGR
{
void Pgr::bin_points(const std::vector<Point> & cloud)
{
  // Start with the same unsorted list of points as the input cloud, but we can
  // also start counting up how many points are in each pillar
  for (size_t i = 0; i < cloud.size(); i++) {
    const Point & p = cloud[i];

    // Invalid returns (e.g. NaN in organized clouds) cannot be binned
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      point_pillars_[i] = -1;
      continue;
    }

    // Points inside the robot radius are not considered
    if (p.x * p.x + p.y * p.y < params_.robot_radius * params_.robot_radius) {
      point_pillars_[i] = -1;
      continue;
    }

    // Points outside the grid footprint are not considered
    if (std::abs(p.x) >= params_.grid_half_extent || std::abs(p.y) >= params_.grid_half_extent) {
      point_pillars_[i] = -1;
      continue;
    }

    int p_x = static_cast<int>(std::floor(p.x / params_.pillar_width)) + pillars_side_ / 2;
    int p_y = static_cast<int>(std::floor(p.y / params_.pillar_width)) + pillars_side_ / 2;

    // Guard against float rounding at the grid border
    if (p_x < 0 || p_x >= pillars_side_ || p_y < 0 || p_y >= pillars_side_) {
      point_pillars_[i] = -1;
      continue;
    }

    point_pillars_[i] = p_x * pillars_side_ + p_y;
    pillar_counts_[point_pillars_[i]]++;
  }

  // With counts known, we can compute starting indices for each pillar
  pillar_starts_[0] = 0;
  for (int i = 1; i < pillars_side_ * pillars_side_; i++) {
    pillar_starts_[i] = pillar_starts_[i - 1] + pillar_counts_[i - 1];
  }

  // Reset counts to use them as running indices while filling in the sorted list of points
  std::fill(pillar_counts_.begin(), pillar_counts_.end(), 0);

  // Now we can fill in the sorted list of points, using the starting indices and counts
  for (size_t i = 0; i < cloud.size(); i++) {
    int pillar_index = point_pillars_[i];
    if (pillar_index == -1) {
      continue;
    }

    int sorted_index = pillar_starts_[pillar_index] + pillar_counts_[pillar_index];
    pillar_points_[sorted_index] = static_cast<int>(i);
    pillar_counts_[pillar_index]++;
  }
}

float Pgr::calc_lgb(int p_x, int p_y) const
{
  // Lowest point of the surrounding pillars, excluding the pillar itself
  float min = std::numeric_limits<float>::max();

  for (int dx = -params_.env_radius; dx <= params_.env_radius; dx++) {
    for (int dy = -params_.env_radius; dy <= params_.env_radius; dy++) {
      int neighbor_x = p_x + dx;
      int neighbor_y = p_y + dy;
      int neighbor_index = neighbor_x * pillars_side_ + neighbor_y;

      if (dx == 0 && dy == 0) {
        continue;
      }

      if (neighbor_x < 0 || neighbor_x >= pillars_side_ || neighbor_y < 0 || neighbor_y >= pillars_side_) {
        continue;
      }

      if (pillar_counts_[neighbor_index] == 0) {
        continue;  // No points in this neighboring pillar
      }

      min = std::min(min, mins_[neighbor_index]);
    }
  }

  return min;
}

std::vector<Point> Pgr::process(const std::vector<Point> & in)
{
  if (in.size() > NUM_POINTS) {
    throw std::runtime_error("Input cloud has too many points for the fixed-size buffers");
  }

  // Reset data
  std::fill(pillar_starts_.begin(), pillar_starts_.end(), 0);
  std::fill(pillar_counts_.begin(), pillar_counts_.end(), 0);
  std::fill(mins_.begin(), mins_.end(), std::numeric_limits<float>::max());
  std::fill(maxs_.begin(), maxs_.end(), std::numeric_limits<float>::lowest());

  bin_points(in);

  // Copy the original cloud to the output so we can label points in place
  std::vector<Point> output = in;

  // Calculate min and max for each pillar
  for (size_t i = 0; i < in.size(); i++) {
    int pillar_index = point_pillars_[i];
    if (pillar_index == -1) {
      continue;
    }

    mins_[pillar_index] = std::min(mins_[pillar_index], in[i].z);
    maxs_[pillar_index] = std::max(maxs_[pillar_index], in[i].z);
  }

  for (int p_x = 0; p_x < pillars_side_; p_x++) {
    for (int p_y = 0; p_y < pillars_side_; p_y++) {
      int p_idx = p_x * pillars_side_ + p_y;

      if (pillar_counts_[p_idx] == 0) {
        continue;  // No points in this pillar
      }

      float min = mins_[p_idx];
      float max = maxs_[p_idx];

      // Ground is flat and close to the local ground baseline, which is only computed for flat pillars
      const bool is_ground = max - min <= params_.delta_minmax && min - calc_lgb(p_x, p_y) < params_.delta_env;
      const int label = is_ground ? LABEL_GROUND : LABEL_OBJECT;

      for (int pt_idx = pillar_starts_[p_idx]; pt_idx < pillar_starts_[p_idx] + pillar_counts_[p_idx]; pt_idx++) {
        output[pillar_points_[pt_idx]].label = label;
      }
    }
  }

  return output;
}

Pgr::Pgr(const Params & params)
: params_(params),
  pillars_side_(2 * static_cast<int>(std::ceil(params.grid_half_extent / params.pillar_width))),
  pillar_starts_(pillars_side_ * pillars_side_),
  pillar_points_(NUM_POINTS),
  pillar_counts_(pillars_side_ * pillars_side_),
  point_pillars_(NUM_POINTS),
  mins_(pillars_side_ * pillars_side_),
  maxs_(pillars_side_ * pillars_side_)
{
}
}  // namespace PGR
