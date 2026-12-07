#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

#include "m3dgr_livox_preprocess/livox_filter.hpp"

namespace {

using m3dgr_livox_preprocess::filter_points;
using m3dgr_livox_preprocess::FilteredPoint;
using m3dgr_livox_preprocess::FilterParams;
using m3dgr_livox_preprocess::kPointCloud2PointStep;
using m3dgr_livox_preprocess::pack_pointcloud2_bytes;
using m3dgr_livox_preprocess::RawPoint;
using m3dgr_livox_preprocess::summarize_latencies;

TEST(LivoxFilterTest, StripsZerosNonFiniteAndOutOfRange) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  const std::vector<RawPoint> input = {
      {100U, 0.0F, 0.0F, 0.0F, 0U, 0U, 0U},        // (0,0,0) placeholder
      {200U, nan, 1.0F, 0.0F, 10U, 0U, 0U},        // NaN
      {300U, 1.0F, inf, 0.0F, 10U, 0U, 0U},        // Inf
      {400U, 0.5F, 0.0F, 0.0F, 20U, 0U, 1U},       // < min_range_m (0.5 < 1.0)
      {500U, 101.0F, 0.0F, 0.0F, 30U, 0U, 1U},     // > max_range_m
      {50000000U, 3.0F, 4.0F, 0.0F, 77U, 1U, 2U},  // valid r = 5.0 m, 0.05 s
      {99000000U, 1.0F, 0.0F, 0.0F, 42U, 0U, 3U},  // exact boundary r = 1.0 m
  };

  std::vector<FilteredPoint> out;
  const FilterParams params{1.0F, 100.0F, 0.0F};
  const auto stats = filter_points(input.data(), input.size(), params, out);

  EXPECT_EQ(stats.n_input, 7U);
  EXPECT_EQ(stats.n_dropped_zero, 1U);
  EXPECT_EQ(stats.n_dropped_nonfinite, 2U);
  EXPECT_EQ(stats.n_dropped_range, 2U);
  ASSERT_EQ(stats.n_output, 2U);

  EXPECT_FLOAT_EQ(out[0].x, 3.0F);
  EXPECT_FLOAT_EQ(out[0].y, 4.0F);
  EXPECT_FLOAT_EQ(out[0].intensity, 77.0F);
  EXPECT_NEAR(out[0].time_s, 0.05F, 1e-7F);
  EXPECT_EQ(out[0].line, 2U);

  EXPECT_FLOAT_EQ(out[1].x, 1.0F);
  EXPECT_NEAR(out[1].time_s, 0.099F, 1e-7F);
}

TEST(LivoxFilterTest, RejectsInvalidRangeParams) {
  std::vector<FilteredPoint> out;
  EXPECT_THROW(filter_points(nullptr, 0U, FilterParams{5.0F, 5.0F, 0.0F}, out),
               std::invalid_argument);
  EXPECT_THROW(filter_points(nullptr, 0U, FilterParams{-1.0F, 10.0F, 0.0F}, out),
               std::invalid_argument);
  EXPECT_THROW(filter_points(nullptr, 0U, FilterParams{1.0F, 10.0F, -0.5F}, out),
               std::invalid_argument);
}

TEST(LivoxFilterTest, PacksLittleEndianPointCloud2Bytes) {
  const std::vector<FilteredPoint> pts = {
      {25000000U, 1.5F, -2.5F, 3.25F, 128.0F, 0.025F, 128U, 0U, 1U},
  };
  std::vector<std::uint8_t> bytes;
  pack_pointcloud2_bytes(pts, bytes);
  ASSERT_EQ(bytes.size(), kPointCloud2PointStep);

  float unpacked[5] = {};
  std::memcpy(unpacked, bytes.data(), kPointCloud2PointStep);
  EXPECT_FLOAT_EQ(unpacked[0], 1.5F);
  EXPECT_FLOAT_EQ(unpacked[1], -2.5F);
  EXPECT_FLOAT_EQ(unpacked[2], 3.25F);
  EXPECT_FLOAT_EQ(unpacked[3], 128.0F);
  EXPECT_FLOAT_EQ(unpacked[4], 0.025F);
}

TEST(LivoxFilterTest, VoxelDownsampleAveragesCentroidsAndIntensity) {
  const std::vector<RawPoint> input = {
      {10000000U, 1.06F, 0.02F, 0.02F, 10U, 0U, 0U},
      {20000000U, 1.12F, 0.08F, 0.08F, 20U, 0U, 0U},
      {30000000U, 2.05F, 0.05F, 0.05F, 50U, 0U, 1U},
  };
  std::vector<FilteredPoint> out;
  const auto stats =
      filter_points(input.data(), input.size(), FilterParams{0.5F, 10.0F, 0.15F}, out);

  ASSERT_EQ(stats.n_output, 2U);
  const FilteredPoint* p0 = (out[0].x < out[1].x) ? &out[0] : &out[1];
  const FilteredPoint* p1 = (out[0].x < out[1].x) ? &out[1] : &out[0];
  EXPECT_NEAR(p0->x, 1.09F, 1e-5F);
  EXPECT_NEAR(p0->y, 0.05F, 1e-5F);
  EXPECT_NEAR(p0->intensity, 15.0F, 1e-5F);
  EXPECT_NEAR(p0->time_s, 0.015F, 1e-6F);
  EXPECT_NEAR(p1->x, 2.05F, 1e-5F);
  EXPECT_NEAR(p1->intensity, 50.0F, 1e-5F);
}

TEST(LivoxFilterTest, SummarizesLatencies) {
  const auto summary = summarize_latencies({100.0, 50.0, 200.0, 150.0, 250.0});
  EXPECT_EQ(summary.count, 5U);
  EXPECT_DOUBLE_EQ(summary.min_us, 50.0);
  EXPECT_DOUBLE_EQ(summary.mean_us, 150.0);
  EXPECT_DOUBLE_EQ(summary.median_us, 150.0);
  EXPECT_DOUBLE_EQ(summary.max_us, 250.0);
  EXPECT_GT(summary.p95_us, 200.0);
  EXPECT_LE(summary.p99_us, 250.0);
}

}  // namespace
