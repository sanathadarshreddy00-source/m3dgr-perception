#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace m3dgr_livox_preprocess {

/// Raw point extracted from a Livox CustomPoint message.
struct RawPoint {
  std::uint32_t offset_time_ns{0};
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
  std::uint8_t reflectivity{0};
  std::uint8_t tag{0};
  std::uint8_t line{0};
};

/// Preprocessed point with relative timestamp in seconds.
struct FilteredPoint {
  std::uint32_t offset_time_ns{0};
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
  float intensity{0.0F};
  float time_s{0.0F};
  std::uint8_t reflectivity{0};
  std::uint8_t tag{0};
  std::uint8_t line{0};
};

/// Range and optional voxel-grid parameters.
struct FilterParams {
  float min_range_m{1.0F};
  float max_range_m{100.0F};
  float voxel_size_m{0.0F};  ///< Disabled when <= 0.
};

/// Point-count breakdown for one filtered scan.
struct FilterStats {
  std::size_t n_input{0};
  std::size_t n_output{0};
  std::size_t n_dropped_nonfinite{0};
  std::size_t n_dropped_zero{0};
  std::size_t n_dropped_range{0};
};

/// Summary statistics over per-scan latencies in microseconds.
struct LatencySummary {
  std::size_t count{0};
  double min_us{0.0};
  double mean_us{0.0};
  double median_us{0.0};
  double p95_us{0.0};
  double p99_us{0.0};
  double max_us{0.0};
};

/// Binary PointCloud2 point record size in bytes (x, y, z, intensity, time).
constexpr std::size_t kPointCloud2PointStep = 20U;

/// Strip non-finite points, (0, 0, 0) placeholders, and out-of-range returns,
/// compute relative point time offset_time_ns * 1e-9 s, and optionally voxel-average.
FilterStats filter_points(const RawPoint* points, std::size_t count, const FilterParams& params,
                          std::vector<FilteredPoint>& out);

/// Pack filtered points as tightly packed little-endian (x, y, z, intensity, time) float32s.
void pack_pointcloud2_bytes(const std::vector<FilteredPoint>& points,
                            std::vector<std::uint8_t>& out_bytes);

/// Compute min, mean, median, p95, p99, and max over unsorted latency samples (us).
LatencySummary summarize_latencies(const std::vector<double>& samples_us);

}  // namespace m3dgr_livox_preprocess
