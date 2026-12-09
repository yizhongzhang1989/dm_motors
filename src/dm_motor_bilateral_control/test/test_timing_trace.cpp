#include "dm_motor_bilateral_control/timing_trace.hpp"
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <unistd.h>

using dm_motor_bilateral_control::TimingTrace;

namespace
{
std::string path(const char * name)
{
  return (std::filesystem::temp_directory_path() /
    (std::string("bilateral-trace-") + std::to_string(getpid()) + "-" + name)).string();
}
std::string contents(const std::string & filename)
{
  std::ifstream input(filename);
  return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}
}

TEST(TimingTrace, BoundedStorageReportsTruncationAndNeverOverwritesAnExistingFile)
{
  const auto filename = path("bounded.csv");
  std::filesystem::remove(filename);
  TimingTrace trace(filename, 2);
  TimingTrace::Record row;
  row.kind = 3; row.host_time = 12.25; row.control_time = 12.249;
  row.feedback_sequence = {1234567890123ULL, 9876543210123ULL};
  row.target_sequence = {42, 43};
  for (int i = 0; i < 10; ++i) {trace.record(row);}
  EXPECT_EQ(trace.size(), 2u);
  EXPECT_EQ(trace.dropped(), 8u);
  EXPECT_TRUE(contents(filename).empty());  // No disk writes during acquisition.
  EXPECT_TRUE(trace.flush());
  const auto saved = contents(filename);
  EXPECT_NE(saved.find("1234567890123,9876543210123,42,43"), std::string::npos);
  EXPECT_NE(saved.find("rows=2 dropped=8 capacity=2"), std::string::npos);
  EXPECT_TRUE(trace.flush());
  EXPECT_EQ(saved, contents(filename));
  EXPECT_THROW(TimingTrace(filename, 2), std::runtime_error);
  EXPECT_EQ(saved, contents(filename));
  std::filesystem::remove(filename);
}

TEST(TimingTrace, InvalidConfigurationNeverCreatesAFile)
{
  const auto filename = path("invalid.csv");
  std::filesystem::remove(filename);
  EXPECT_THROW(TimingTrace(filename, 0), std::invalid_argument);
  EXPECT_THROW(TimingTrace(filename, 2000001), std::invalid_argument);
  EXPECT_FALSE(std::filesystem::exists(filename));
}
