#include "mapping_cpp_core/fastslam_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>
#include <vector>

namespace {

using mapping_cpp_core::GridSpec;
using mapping_cpp_core::Pose2D;

inline double normalize_angle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

bool inside(double x, double y, const GridSpec &spec) {
  const double gx = (x - spec.origin_x) / spec.resolution;
  const double gy = (y - spec.origin_y) / spec.resolution;
  return 0.0 <= gx && gx < spec.size && 0.0 <= gy && gy < spec.size;
}

bool finite_pose(const Pose2D &pose) {
  return std::isfinite(pose.x) && std::isfinite(pose.y) &&
         std::isfinite(pose.theta);
}

std::size_t checked_grid_cells(const GridSpec &spec) {
  if (spec.size <= 0 || spec.size > 2000 || !std::isfinite(spec.resolution) ||
      spec.resolution <= 0 || !std::isfinite(spec.origin_x) ||
      !std::isfinite(spec.origin_y) || !std::isfinite(spec.size * spec.resolution)) {
    throw std::invalid_argument("Invalid FastSLAM grid");
  }
  return static_cast<std::size_t>(spec.size) * spec.size;
}

double clip_distance(double origin, double direction, double min, double max) {
  if (direction > 0.0) {
    return (max - origin) / direction;
  }
  if (direction < 0.0) {
    return (min - origin) / direction;
  }
  return std::numeric_limits<double>::infinity();
}

inline std::pair<int, int> world_to_grid(double wx, double wy,
                                         const GridSpec &spec) {
  int gx = static_cast<int>(std::floor((wx - spec.origin_x) / spec.resolution));
  int gy = static_cast<int>(std::floor((wy - spec.origin_y) / spec.resolution));
  return {gx, gy};
}

Pose2D apply_odom_delta(const Pose2D &pose, double dr1, double dt, double dr2) {
  Pose2D updated{};
  updated.x = pose.x + dt * std::cos(pose.theta + dr1);
  updated.y = pose.y + dt * std::sin(pose.theta + dr1);
  updated.theta = normalize_angle(pose.theta + dr1 + dr2);
  return updated;
}

} // namespace

namespace mapping_cpp_core {

double log_odds_to_prob(double l) {
  return 1.0 / (1.0 + std::exp(-l));
}

GridParticle::GridParticle(const Pose2D &pose, const GridSpec &grid_spec,
                           const SensorModel &sensor_model,
                           const ScanParams &scan_params)
    : pose(pose), grid_spec_(grid_spec), sensor_model_(sensor_model),
      scan_params_(scan_params) {
  if (!finite_pose(pose)) {
    throw std::invalid_argument("Initial particle pose must be finite");
  }
  grid.resize(checked_grid_cells(grid_spec), 0.0f);
}

void GridParticle::move_odom(double dr1, double dt, double dr2,
                             const std::array<double, 4> &noise) {
  static thread_local std::mt19937 rng{std::random_device{}()};

  const double a1 = noise[0];
  const double a2 = noise[1];
  const double a3 = noise[2];
  const double a4 = noise[3];

  const double std_r1 = a1 * std::abs(dr1) + a2 * std::abs(dt);
  const double std_t = a3 * std::abs(dt) + a4 * (std::abs(dr1) + std::abs(dr2));
  const double std_r2 = a1 * std::abs(dr2) + a2 * std::abs(dt);

  const auto sample = [&](double sigma) {
    if (!std::isfinite(sigma) || sigma < 0.0) {
      throw std::invalid_argument("Odometry sigma must be finite and nonnegative");
    }
    return sigma == 0.0 ? 0.0 : std::normal_distribution<double>(0.0, sigma)(rng);
  };

  const double delta_r1_hat = dr1 + sample(std_r1);
  const double delta_t_hat = dt + sample(std_t);
  const double delta_r2_hat = dr2 + sample(std_r2);
  pose = apply_odom_delta(pose, delta_r1_hat, delta_t_hat, delta_r2_hat);
}

double GridParticle::update_grid_and_weight(const std::vector<float> &ranges,
                                            double angle_min,
                                            double angle_increment,
                                            double range_min, double range_max,
                                            const Pose2D &sensor_in_base) {
  const double c = std::cos(pose.theta);
  const double s = std::sin(pose.theta);
  const double sx = pose.x + c * sensor_in_base.x - s * sensor_in_base.y;
  const double sy = pose.y + s * sensor_in_base.x + c * sensor_in_base.y;
  if (!inside(sx, sy, grid_spec_)) {
    return weight = 0.0;
  }
  const auto [start_x, start_y] = world_to_grid(sx, sy, grid_spec_);
  const int size = grid_spec_.size;
  const double extent = size * grid_spec_.resolution;
  const double random_likelihood = sensor_model_.z_rand / range_max;

  struct Ray {
    int x;
    int y;
    bool hit;
  };
  std::vector<Ray> rays;
  double log_sum = 0.0;
  int hit_count = 0;
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double rel_angle = angle_min + static_cast<double>(i) * angle_increment;
    const double centered = std::abs(normalize_angle(rel_angle - scan_params_.front_view_center));
    if (centered > scan_params_.front_view_half_angle) {
      continue;
    }
    const double density = std::pow(centered / scan_params_.front_view_half_angle,
                                    scan_params_.ray_density_decay_power);
    const int skip = scan_params_.center_ray_skip_min + static_cast<int>(
        density * (scan_params_.ray_skip - scan_params_.center_ray_skip_min));
    if (i % static_cast<std::size_t>(skip) != 0) {
      continue;
    }

    const double r = ranges[i];
    const bool no_return = r == std::numeric_limits<double>::infinity() || r == range_max;
    if (!no_return && (!std::isfinite(r) || r < range_min || r > range_max)) {
      continue;
    }
    const double angle = pose.theta + sensor_in_base.theta +
                         scan_params_.sensor_yaw_offset + rel_angle;
    const double dx = std::cos(angle);
    const double dy = std::sin(angle);
    const double travel = no_return ? range_max : r;
    const bool hit = !no_return && inside(sx + travel * dx, sy + travel * dy, grid_spec_);
    const double distance = std::min({
        travel, clip_distance(sx, dx, grid_spec_.origin_x, grid_spec_.origin_x + extent),
        clip_distance(sy, dy, grid_spec_.origin_y, grid_spec_.origin_y + extent),
    });
    const auto [end_x, end_y] = world_to_grid(sx + distance * dx, sy + distance * dy, grid_spec_);
    const int gx = std::clamp(end_x, 0, size - 1);
    const int gy = std::clamp(end_y, 0, size - 1);
    rays.push_back({gx, gy, hit});
    if (hit) {
      // Every likelihood uses the same prior map. Apply evidence only after scoring.
      const float prior = grid[gy * size + gx];
      const double occupied = std::abs(prior) < 0.5 ? 0.3 : log_odds_to_prob(prior);
      log_sum += std::log(std::max(sensor_model_.z_hit * occupied + random_likelihood, 1e-12));
      ++hit_count;
    }
  }

  const auto update = [&](int x, int y, double change) {
    float &cell = grid[y * size + x];
    cell = std::clamp(cell + static_cast<float>(change),
                      static_cast<float>(sensor_model_.l_min),
                      static_cast<float>(sensor_model_.l_max));
  };
  for (const auto &ray : rays) {
    const int dx = std::abs(ray.x - start_x);
    const int dy = -std::abs(ray.y - start_y);
    const int step_x = start_x < ray.x ? 1 : -1;
    const int step_y = start_y < ray.y ? 1 : -1;
    int error = dx + dy;
    int x = start_x;
    int y = start_y;
    while (x != ray.x || y != ray.y) {
      update(x, y, sensor_model_.l_free);
      const int twice = 2 * error;
      if (twice >= dy) {
        error += dy;
        x += step_x;
      }
      if (twice <= dx) {
        error += dx;
        y += step_y;
      }
    }
    if (!ray.hit) {
      update(x, y, sensor_model_.l_free);
    }
  }
  for (const auto &ray : rays) {
    if (ray.hit) {
      update(ray.x, ray.y, sensor_model_.l_occ);
    }
  }

  weight = hit_count ? std::exp(log_sum / hit_count) : (rays.empty() ? 0.0 : 1e-6);
  return weight;
}

FastSlamCore::FastSlamCore(int num_particles, const GridSpec &grid_spec,
                           const SensorModel &sensor_model,
                           const ScanParams &scan_params,
                           const Pose2D &initial_pose)
    : num_particles_(num_particles), grid_spec_(grid_spec),
      sensor_model_(sensor_model), scan_params_(scan_params),
      best_fused_(initial_pose, grid_spec, sensor_model, scan_params) {
  constexpr double pi = 3.141592653589793;
  if (num_particles_ <= 0 || num_particles_ > 2000 ||
      static_cast<std::size_t>(num_particles_) * checked_grid_cells(grid_spec) > 64000000) {
    throw std::invalid_argument("Particle count or FastSLAM memory limit exceeded");
  }
  if (!inside(initial_pose.x, initial_pose.y, grid_spec) ||
      !std::isfinite(sensor_model.z_hit) || sensor_model.z_hit <= 0 ||
      !std::isfinite(sensor_model.z_rand) || sensor_model.z_rand < 0 ||
      !std::isfinite(sensor_model.l_occ) || sensor_model.l_occ <= 0 ||
      !std::isfinite(sensor_model.l_free) || sensor_model.l_free >= 0 ||
      !std::isfinite(sensor_model.l_min) || sensor_model.l_min >= 0 ||
      !std::isfinite(sensor_model.l_max) || sensor_model.l_max <= 0 ||
      sensor_model.l_min < -100 || sensor_model.l_max > 100 ||
      scan_params.center_ray_skip_min < 1 || scan_params.ray_skip < scan_params.center_ray_skip_min ||
      !std::isfinite(scan_params.front_view_half_angle) || scan_params.front_view_half_angle <= 0 ||
      scan_params.front_view_half_angle > pi || !std::isfinite(scan_params.front_view_center) ||
      !std::isfinite(scan_params.sensor_yaw_offset) ||
      !std::isfinite(scan_params.ray_density_decay_power) || scan_params.ray_density_decay_power < 0) {
    throw std::invalid_argument("Invalid FastSLAM initial pose, scan parameters or sensor model");
  }

  particles_.reserve(static_cast<std::size_t>(num_particles_));
  for (int i = 0; i < num_particles_; ++i) {
    particles_.emplace_back(initial_pose, grid_spec_, sensor_model_, scan_params_);
  }

  weights_.assign(static_cast<std::size_t>(num_particles_),
                  1.0 / static_cast<double>(num_particles_));
  has_best_ = true;
}

void FastSlamCore::predict(double dr1, double dt, double dr2,
                           const std::array<double, 4> &noise) {
  if (!finite_pose({dr1, dt, dr2}) || dt < 0.0 ||
      std::any_of(noise.begin(), noise.end(), [](double value) {
        return !std::isfinite(value) || value < 0.0;
      })) {
    throw std::invalid_argument("Invalid odometry delta or noise");
  }
  for (auto &p : particles_) {
    p.move_odom(dr1, dt, dr2, noise);
  }
}

void FastSlamCore::propagate_best_pose(double dr1, double dt, double dr2) {
  best_fused_.pose = apply_odom_delta(best_fused_.pose, dr1, dt, dr2);
}

bool FastSlamCore::process_scan(const std::vector<float> &ranges,
                                double angle_min, double angle_increment,
                                double range_min, double range_max,
                                const Pose2D &sensor_in_base) {
  if (!std::isfinite(angle_min) || !std::isfinite(angle_increment) || angle_increment == 0.0 ||
      !std::isfinite(range_min) || !std::isfinite(range_max) ||
      range_min <= 0.0 || range_min >= range_max || !finite_pose(sensor_in_base) ||
      ranges.empty() || ranges.size() > 2000) {
    return false;
  }
  std::vector<double> new_weights;
  new_weights.reserve(particles_.size());

  for (auto &p : particles_) {
    new_weights.push_back(
        p.update_grid_and_weight(ranges, angle_min, angle_increment, range_min,
                                 range_max, sensor_in_base));
  }

  double total = std::accumulate(new_weights.begin(), new_weights.end(), 0.0);
  if (total == 0.0) {
    return false;
  }
  if (total <= 1e-20 || !std::isfinite(total)) {
    const double uniform_w = 1.0 / static_cast<double>(particles_.size());
    weights_.assign(particles_.size(), uniform_w);
  } else {
    weights_.resize(new_weights.size());
    for (std::size_t i = 0; i < new_weights.size(); ++i) {
      weights_[i] = new_weights[i] / total;
    }
  }

  // Fuse best estimate
  const std::size_t grid_len =
      static_cast<std::size_t>(grid_spec_.size * grid_spec_.size);
  std::vector<float> fused_grid(grid_len, 0.0f);

  double mean_x = 0.0;
  double mean_y = 0.0;
  double sin_sum = 0.0;
  double cos_sum = 0.0;

  for (std::size_t i = 0; i < particles_.size(); ++i) {
    const double w = weights_[i];
    const auto &p = particles_[i];
    mean_x += w * p.pose.x;
    mean_y += w * p.pose.y;
    sin_sum += w * std::sin(p.pose.theta);
    cos_sum += w * std::cos(p.pose.theta);

    for (std::size_t idx = 0; idx < grid_len; ++idx) {
      fused_grid[idx] += static_cast<float>(w * static_cast<double>(p.grid[idx]));
    }
  }

  const double mean_theta = std::atan2(sin_sum, cos_sum);

  best_fused_.pose = Pose2D{mean_x, mean_y, mean_theta};
  best_fused_.grid.swap(fused_grid);
  best_fused_.weight = 1.0;
  has_best_ = true;
  return true;
}

void FastSlamCore::resample() {
  static thread_local std::mt19937 rng{std::random_device{}()};

  if (weights_.size() != particles_.size()) {
    return;
  }

  std::vector<int> idxs(particles_.size());
  const double step = 1.0 / static_cast<double>(particles_.size());
  std::uniform_real_distribution<double> uni(0.0, step);
  const double r = uni(rng);

  double c = weights_[0];
  std::size_t i = 0;
  for (std::size_t m = 0; m < particles_.size(); ++m) {
    const double u = r + static_cast<double>(m) * step;
    while (u > c && i + 1 < weights_.size()) {
      ++i;
      c += weights_[i];
    }
    idxs[m] = static_cast<int>(i);
  }

  std::vector<GridParticle> new_particles;
  new_particles.reserve(particles_.size());
  for (int idx : idxs) {
    new_particles.push_back(particles_[static_cast<std::size_t>(idx)]);
  }

  particles_.swap(new_particles);
  const double uniform_w = 1.0 / static_cast<double>(particles_.size());
  weights_.assign(particles_.size(), uniform_w);
}

Pose2D FastSlamCore::last_best_pose() const {
  if (!has_best_ || best_fused_.grid.empty()) {
    if (!particles_.empty()) {
      return particles_.front().pose;
    }
    return Pose2D{};
  }
  return best_fused_.pose;
}

const std::vector<float> &FastSlamCore::last_best_grid() const {
  if (!has_best_ || best_fused_.grid.empty()) {
    return particles_.front().grid;
  }
  return best_fused_.grid;
}

std::vector<int8_t> FastSlamCore::occupancy_grid_data() const {
  const auto &grid_ref = last_best_grid();
  std::vector<int8_t> data(grid_ref.size(), -1);

  for (std::size_t idx = 0; idx < grid_ref.size(); ++idx) {
    const float l = grid_ref[idx];
    if (std::abs(l) < 1e-3f) {
      data[idx] = -1;
    } else {
      const double p = log_odds_to_prob(l);
      const int8_t val =
          static_cast<int8_t>(std::lround(std::clamp(p, 0.0, 1.0) * 100.0));
      data[idx] = val;
    }
  }
  return data;
}

} // namespace mapping_cpp_core
