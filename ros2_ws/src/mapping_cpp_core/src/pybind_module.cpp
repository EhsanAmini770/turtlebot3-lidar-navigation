#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cstring>
#include <vector>

#include "mapping_cpp_core/fastslam_core.hpp"

namespace py = pybind11;
using mapping_cpp_core::FastSlamCore;
using mapping_cpp_core::GridSpec;
using mapping_cpp_core::Pose2D;
using mapping_cpp_core::ScanParams;
using mapping_cpp_core::SensorModel;

PYBIND11_MODULE(mapping_cpp_core, m) {
  m.doc() = "FastSLAM core implemented in C++";

  py::class_<FastSlamCore>(m, "FastSlamCore")
      .def(py::init([](int num_particles, int grid_size, double grid_resolution,
                       double origin_x, double origin_y, double z_hit,
                       double z_rand, double l_occ, double l_free,
                       double l_min, double l_max, int ray_skip_max,
                       double front_view_half_angle, double front_view_center,
                       double ray_density_decay_power, int center_ray_skip_min,
                       double sensor_yaw_offset, double init_x, double init_y,
                       double init_theta) {
             GridSpec grid_spec{grid_size, grid_resolution, origin_x, origin_y};
             SensorModel sensor_model{z_hit,  z_rand, l_occ,
                                      l_free, l_min, l_max};
             ScanParams scan_params{ray_skip_max,
                                    front_view_half_angle,
                                    front_view_center,
                                    ray_density_decay_power,
                                    center_ray_skip_min,
                                    sensor_yaw_offset};
             Pose2D pose{init_x, init_y, init_theta};
             return std::make_unique<FastSlamCore>(
                 num_particles, grid_spec, sensor_model, scan_params, pose);
           }),
           py::arg("num_particles"), py::arg("grid_size"),
           py::arg("grid_resolution"), py::arg("origin_x"), py::arg("origin_y"),
           py::arg("z_hit"), py::arg("z_rand"), py::arg("l_occ"),
           py::arg("l_free"), py::arg("l_min"), py::arg("l_max"),
           py::arg("ray_skip_max"), py::arg("front_view_half_angle"),
           py::arg("front_view_center"), py::arg("ray_density_decay_power"),
           py::arg("center_ray_skip_min"), py::arg("sensor_yaw_offset"),
           py::arg("init_x"), py::arg("init_y"), py::arg("init_theta"))

      .def("predict",
           &FastSlamCore::predict, py::arg("dr1"), py::arg("dt"),
           py::arg("dr2"), py::arg("noise"))

      .def("propagate_best_pose", &FastSlamCore::propagate_best_pose,
           py::arg("dr1"), py::arg("dt"), py::arg("dr2"))

      .def("process_scan",
           [](FastSlamCore &core,
              py::array_t<float,
                          py::array::c_style | py::array::forcecast> ranges,
              double angle_min, double angle_increment, double range_min,
              double range_max, double sensor_x, double sensor_y, double sensor_yaw) {
             const auto buf = ranges.request();
             std::vector<float> vals(buf.size);
             std::memcpy(vals.data(), buf.ptr, buf.size * sizeof(float));
             return core.process_scan(vals, angle_min, angle_increment, range_min,
                                      range_max, {sensor_x, sensor_y, sensor_yaw});
           },
           py::arg("ranges"), py::arg("angle_min"), py::arg("angle_increment"),
           py::arg("range_min"), py::arg("range_max"), py::arg("sensor_x") = 0.0,
           py::arg("sensor_y") = 0.0, py::arg("sensor_yaw") = 0.0)

      .def("resample", &FastSlamCore::resample)

      .def("last_best_pose",
           [](const FastSlamCore &core) {
             const Pose2D pose = core.last_best_pose();
             return py::make_tuple(pose.x, pose.y, pose.theta);
           })

      .def("last_best_grid",
           [](const FastSlamCore &core) {
             const auto &grid = core.last_best_grid();
             return py::array_t<float>(grid.size(), grid.data());
           })

      .def("occupancy_grid_data",
           [](const FastSlamCore &core) {
             const auto data = core.occupancy_grid_data();
             auto arr = py::array_t<int8_t>(data.size());
             auto buf = arr.request();
             std::memcpy(buf.ptr, data.data(), data.size() * sizeof(int8_t));
             return arr;
           })

      .def("grid_meta",
           [](const FastSlamCore &core) {
             const GridSpec spec = core.grid_spec();
             return py::make_tuple(spec.resolution, spec.size, spec.size,
                                   spec.origin_x, spec.origin_y);
           })

      .def("has_best", &FastSlamCore::has_best);
}
