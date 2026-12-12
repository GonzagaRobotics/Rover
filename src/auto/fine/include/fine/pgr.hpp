// Implementation of a Pillar Ground Removal algorithm, from: https://arxiv.org/html/2410.00582v1

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace PGR
{
const int LABEL_NOT_CONSIDERED = 0;
const int LABEL_UNKNOWN = 1;
const int LABEL_GROUND = 2;
const int LABEL_OBJECT = 3;

/// Capacity of the fixed-size buffers, sized to the densest supported scan
constexpr int NUM_POINTS = 128 * 1024;

struct Point
{
  float x;
  float y;
  float z;
  std::int32_t label;
};

struct Params
{
  float robot_radius;

  float grid_half_extent;
  float pillar_width;

  float delta_minmax;
  float delta_env;
  /// Neighbourhood radius of the local ground baseline, in pillars
  int env_radius;
};

/// Labels the points of a cloud as ground or object, using a grid of vertical pillars centred on the sensor
class Pgr
{
private:
  Params params_;
  int pillars_side_;

  /// Has the starting index in pillar_points_ of the given pillar.
  std::vector<int> pillar_starts_;
  /// Has indices of all points in the cloud, sorted by pillar.
  std::vector<int> pillar_points_;
  /// Helper to track how many points are in each pillar while filling pillar_points_.
  std::vector<int> pillar_counts_;
  /// Needed at the beginning to know how many points are in each pillar, so we can compute the starting indices.
  std::vector<int> point_pillars_;

  std::vector<float> mins_;
  std::vector<float> maxs_;

  /// Counting sort of point indices by pillar
  void bin_points(const std::vector<Point> & cloud);
  float calc_lgb(int p_x, int p_y) const;

public:
  explicit Pgr(const Params & params);

  /// Returns the points in the same order as given, each with its label set.
  std::vector<Point> process(const std::vector<Point> & in);
};
}  // namespace PGR
