#include "m3dgr_livox_preprocess/livox_filter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <unordered_map>

namespace m3dgr_livox_preprocess {
namespace {

struct VoxelKey {
  std::int32_t kx{0};
  std::int32_t ky{0};
  std::int32_t kz{0};

  bool operator==(const VoxelKey& other) const noexcept {
    return kx == other.kx && ky == other.ky && kz == other.kz;
  }
};

struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey& k) const noexcept {
    const std::uint64_t a = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.kx));
    const std::uint64_t b = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.ky));
    const std::uint64_t c = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.kz));
    return static_cast<std::size_t>(a * 73856093ULL ^ b * 19349663ULL ^ c * 83492791ULL);
  }
};

struct VoxelAccum {
  double sum_x{0.0};
  double sum_y{0.0};
  double sum_z{0.0};
  double sum_intensity{0.0};
  double sum_time_s{0.0};
  std::size_t count{0};
  std::uint32_t first_offset_ns{0};
  std::uint8_t first_refl{0};
  std::uint8_t first_tag{0};
  std::uint8_t first_line{0};
};

double percentile_sorted(const std::vector<double>& sorted, double fraction) {
  if (sorted.empty()) {
    return 0.0;
  }
  const double pos = fraction * static_cast<double>(sorted.size() - 1U);
  const auto lo = static_cast<std::size_t>(std::floor(pos));
  const auto hi = static_cast<std::size_t>(std::ceil(pos));
  if (lo == hi) {
    return sorted[lo];
  }
  const double alpha = pos - static_cast<double>(lo);
  return sorted[lo] + alpha * (sorted[hi] - sorted[lo]);
}

void apply_voxel_downsample(float voxel_size_m, std::vector<FilteredPoint>& points) {
  if (points.empty()) {
    return;
  }
  const float inv_voxel = 1.0F / voxel_size_m;
  std::unordered_map<VoxelKey, VoxelAccum, VoxelKeyHash> grid;
  grid.reserve(points.size() / 2U + 1U);

  for (const auto& pt : points) {
    const VoxelKey key{
        static_cast<std::int32_t>(std::floor(pt.x * inv_voxel)),
        static_cast<std::int32_t>(std::floor(pt.y * inv_voxel)),
        static_cast<std::int32_t>(std::floor(pt.z * inv_voxel)),
    };
    auto& acc = grid[key];
    if (acc.count == 0U) {
      acc.first_offset_ns = pt.offset_time_ns;
      acc.first_refl = pt.reflectivity;
      acc.first_tag = pt.tag;
      acc.first_line = pt.line;
    }
    acc.sum_x += static_cast<double>(pt.x);
    acc.sum_y += static_cast<double>(pt.y);
    acc.sum_z += static_cast<double>(pt.z);
    acc.sum_intensity += static_cast<double>(pt.intensity);
    acc.sum_time_s += static_cast<double>(pt.time_s);
    acc.count += 1U;
  }

  points.clear();
  points.reserve(grid.size());
  for (const auto& kv : grid) {
    const auto& acc = kv.second;
    const double inv_n = 1.0 / static_cast<double>(acc.count);
    FilteredPoint fp;
    fp.offset_time_ns = acc.first_offset_ns;
    fp.x = static_cast<float>(acc.sum_x * inv_n);
    fp.y = static_cast<float>(acc.sum_y * inv_n);
    fp.z = static_cast<float>(acc.sum_z * inv_n);
    fp.intensity = static_cast<float>(acc.sum_intensity * inv_n);
    fp.time_s = static_cast<float>(acc.sum_time_s * inv_n);
    fp.reflectivity = acc.first_refl;
    fp.tag = acc.first_tag;
    fp.line = acc.first_line;
    points.push_back(fp);
  }
}

}  // namespace

FilterStats filter_points(const RawPoint* points, std::size_t count, const FilterParams& params,
                          std::vector<FilteredPoint>& out) {
  if (!std::isfinite(params.min_range_m) || !std::isfinite(params.max_range_m) ||
      params.min_range_m < 0.0F || params.max_range_m <= params.min_range_m) {
    throw std::invalid_argument("invalid range thresholds: require 0 <= min_range_m < max_range_m");
  }
  if (!std::isfinite(params.voxel_size_m) || params.voxel_size_m < 0.0F) {
    throw std::invalid_argument("invalid voxel_size_m: must be finite and >= 0");
  }

  out.clear();
  out.reserve(count);

  FilterStats stats;
  stats.n_input = count;
  if (count == 0U || points == nullptr) {
    return stats;
  }

  const float min_sq = params.min_range_m * params.min_range_m;
  const float max_sq = params.max_range_m * params.max_range_m;

  for (std::size_t i = 0U; i < count; ++i) {
    const RawPoint& p = points[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      ++stats.n_dropped_nonfinite;
      continue;
    }
    if (p.x == 0.0F && p.y == 0.0F && p.z == 0.0F) {
      ++stats.n_dropped_zero;
      continue;
    }
    const float r2 = p.x * p.x + p.y * p.y + p.z * p.z;
    if (r2 < min_sq || r2 > max_sq) {
      ++stats.n_dropped_range;
      continue;
    }

    FilteredPoint fp;
    fp.offset_time_ns = p.offset_time_ns;
    fp.x = p.x;
    fp.y = p.y;
    fp.z = p.z;
    fp.intensity = static_cast<float>(p.reflectivity);
    // Relative time from header.stamp in seconds (avoids Avia drifted timebase).
    fp.time_s = static_cast<float>(static_cast<double>(p.offset_time_ns) * 1e-9);
    fp.reflectivity = p.reflectivity;
    fp.tag = p.tag;
    fp.line = p.line;
    out.push_back(fp);
  }

  if (params.voxel_size_m > 0.0F) {
    apply_voxel_downsample(params.voxel_size_m, out);
  }
  stats.n_output = out.size();
  return stats;
}

void pack_pointcloud2_bytes(const std::vector<FilteredPoint>& points,
                            std::vector<std::uint8_t>& out_bytes) {
  out_bytes.resize(points.size() * kPointCloud2PointStep);
  if (points.empty()) {
    return;
  }
  std::uint8_t* dst = out_bytes.data();
  for (const auto& p : points) {
    const float fields[5] = {p.x, p.y, p.z, p.intensity, p.time_s};
    std::memcpy(dst, fields, kPointCloud2PointStep);
    dst += kPointCloud2PointStep;
  }
}

LatencySummary summarize_latencies(const std::vector<double>& samples_us) {
  LatencySummary summary;
  if (samples_us.empty()) {
    return summary;
  }
  std::vector<double> sorted(samples_us);
  std::sort(sorted.begin(), sorted.end());

  double sum = 0.0;
  for (double v : sorted) {
    sum += v;
  }
  summary.count = sorted.size();
  summary.min_us = sorted.front();
  summary.mean_us = sum / static_cast<double>(sorted.size());
  summary.median_us = percentile_sorted(sorted, 0.50);
  summary.p95_us = percentile_sorted(sorted, 0.95);
  summary.p99_us = percentile_sorted(sorted, 0.99);
  summary.max_us = sorted.back();
  return summary;
}

}  // namespace m3dgr_livox_preprocess
