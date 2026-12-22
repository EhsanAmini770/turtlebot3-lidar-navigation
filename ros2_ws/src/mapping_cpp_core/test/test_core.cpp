#include "mapping_cpp_core/fastslam_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

using namespace mapping_cpp_core;

namespace {
void require(bool condition) {
  if (!condition) {
    throw std::runtime_error("FastSLAM core regression");
  }
}
} // namespace

int main() {
  const GridSpec grid{12, 0.1, -0.6, -0.6};
  const SensorModel model{0.9, 0.4, 2.0, -0.4, -10.0, 10.0};
  const ScanParams scan{1, 3.141592653589793, 0.0, 1.0, 1, 0.0};
  FastSlamCore core(3, grid, model, scan, {});
  core.predict(0.0, 0.1, 0.0, {0.0, 0.0, 0.0, 0.0});
  require(core.process_scan({0.2f, 0.21f}, 0.0, 0.01, 0.1, 3.0));
  require(std::abs(core.last_best_pose().x - 0.1) < 1e-12);
  require(!core.process_scan({std::numeric_limits<float>::quiet_NaN()}, 0.0, 0.01, 0.1, 3.0));

  bool invalid_rejected = false;
  try {
    core.predict(0.0, 0.1, 0.0, {-1.0, 0.0, 0.0, 0.0});
  } catch (const std::invalid_argument &) {
    invalid_rejected = true;
  }
  require(invalid_rejected);

  const Pose2D origin{0.05, 0.05, 0.0};
  GridParticle first(origin, grid, model, scan);
  GridParticle reverse(origin, grid, model, scan);
  const double direct = first.update_grid_and_weight({0.21f, 0.41f}, 0.0, 0.01, 0.1, 3.0);
  const double backward = reverse.update_grid_and_weight({0.41f, 0.21f}, 0.01, -0.01, 0.1, 3.0);
  require(std::abs(direct - backward) < 1e-12);
  require(first.grid == reverse.grid);

  GridParticle clipped(origin, grid, model, scan);
  require(clipped.update_grid_and_weight({3.0f}, 0.0, 0.01, 0.1, 4.0) > 0.0);
  require(clipped.grid[6 * grid.size + 11] < 0.0);
  require(*std::max_element(clipped.grid.begin(), clipped.grid.end()) == 0.0);
}
