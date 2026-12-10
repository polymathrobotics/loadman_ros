// Copyright (c) 2026-present Polymath Robotics, Inc. All rights reserved
// Proprietary. Any unauthorized copying, distribution, or modification of this software is strictly prohibited.

#include "loadman_driver/loadman_driver.hpp"

#include <cmath>
#include <sstream>
#include <string>
#include <vector>

namespace polymath::loadman_driver
{

namespace
{
static constexpr size_t MAX_LINE_BYTES = 64;
static constexpr char LOAD_KEYWORD[] = "LOAD";
static constexpr char TOTAL_KEYWORD[] = "TOTAL";

static constexpr double LB_TO_KG = 0.45359237;
static constexpr double KG_DECIMAL_SCALE = 1000.0;  // 3 decimals, the gram

/// Returns, in kilograms, the value of a line of the form `<keyword> <integer> <unit>`
std::optional<double> parseMeasurement(const std::string & line, const std::string & keyword)
{
  std::istringstream stream(line);
  std::string word;
  int64_t value;
  std::string unit;
  if (!(stream >> word >> value >> unit) || keyword != word) {
    return std::nullopt;
  }
  if ("LB" == unit) {
    return std::round(static_cast<double>(value) * LB_TO_KG * KG_DECIMAL_SCALE) / KG_DECIMAL_SCALE;
  }
  if ("KG" == unit) {
    return static_cast<double>(value);
  }
  return std::nullopt;
}
}  // namespace

std::vector<Reading> PrintParser::parse(const std::vector<uint8_t> & data)
{
  std::vector<Reading> readings;
  for (const uint8_t byte : data) {
    if ('\n' != byte) {
      line_.push_back(static_cast<char>(byte));
      if (line_.size() > MAX_LINE_BYTES) {
        line_.clear();
      }
      continue;
    }
    // the form feed and carriage return are whitespace to the stream extraction
    if (const auto load = parseMeasurement(line_, LOAD_KEYWORD)) {
      load_ = load;
    } else if (const auto total = parseMeasurement(line_, TOTAL_KEYWORD); total && load_) {
      readings.push_back({*load_, *total});
      load_.reset();
    }
    line_.clear();
  }
  return readings;
}

}  // namespace polymath::loadman_driver
