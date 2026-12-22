#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace mapping_cpp_core {

struct Pose2D {
  double x{};
  double y{};
  double theta{};
};

struct GridSpec {
  int size{};
  double resolution{};
  double origin_x{};
  double origin_y{};
};

struct SensorModel {
  double z_hit{};
  double z_rand{};
  double l_occ{};
  double l_free{};
  double l_min{};
  double l_max{};
};

struct ScanParams {
  int ray_skip{};
  double front_view_half_angle{};
  double front_view_center{};
  double ray_density_decay_power{};
  int center_ray_skip_min{};
  double sensor_yaw_offset{};
};

class GridParticle {
public:
  GridParticle(const Pose2D &pose, const GridSpec &grid_spec,
               const SensorModel &sensor_model, const ScanParams &scan_params);

  void move_odom(double dr1, double dt, double dr2,
                 const std::array<double, 4> &noise);

  double update_grid_and_weight(const std::vector<float> &ranges,
                                double angle_min, double angle_increment,
                                double range_min, double range_max,
                                const Pose2D &sensor_in_base = {});

  Pose2D pose{};
  std::vector<float> grid;
  double weight{1.0};

private:
  GridSpec grid_spec_;
  SensorModel sensor_model_;
  ScanParams scan_params_;
};

class FastSlamCore {
public:
  FastSlamCore(int num_particles, const GridSpec &grid_spec,
               const SensorModel &sensor_model,
               const ScanParams &scan_params, const Pose2D &initial_pose);

  void predict(double dr1, double dt, double dr2,
               const std::array<double, 4> &noise);

  void propagate_best_pose(double dr1, double dt, double dr2);

  bool process_scan(const std::vector<float> &ranges, double angle_min,
                    double angle_increment, double range_min,
                    double range_max, const Pose2D &sensor_in_base = {});

  void resample();

  Pose2D last_best_pose() const;
  const std::vector<float> &last_best_grid() const;
  std::vector<int8_t> occupancy_grid_data() const;
  GridSpec grid_spec() const { return grid_spec_; }
  bool has_best() const { return has_best_; }

private:
  int num_particles_{};
  GridSpec grid_spec_{};
  SensorModel sensor_model_{};
  ScanParams scan_params_{};
  std::vector<GridParticle> particles_;
  std::vector<double> weights_;
  GridParticle best_fused_;
  bool has_best_{false};
};

double log_odds_to_prob(double l);

} // namespace mapping_cpp_core
