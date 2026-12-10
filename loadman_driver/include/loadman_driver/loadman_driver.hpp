// Copyright (c) 2026-present Polymath Robotics, Inc. All rights reserved
// Proprietary. Any unauthorized copying, distribution, or modification of this software is strictly prohibited.

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace polymath::loadman_driver
{

/// @brief One print of the scale, in kilograms.
struct Reading
{
  double load_kg;
  double total_kg;
};

/// @class polymath::loadman_driver::PrintParser
/// @brief Decodes the scale's serial print: a form feed, then the lines `LOAD <n> <unit>` and `TOTAL <n> <unit>`.
/// The unit is `LB` or `KG`; values are converted to kilograms and rounded to 3 decimals.
/// Not thread safe.
class PrintParser
{
public:
  /// @brief Appends bytes of the serial stream, which may split a print anywhere.
  /// A reading completes at each `TOTAL` line that follows a `LOAD` line; other lines, including those with another
  /// unit, are ignored.
  /// @return the readings completed by data, in order
  std::vector<Reading> parse(const std::vector<uint8_t> & data);

private:
  std::string line_;
  std::optional<double> load_;
};

}  // namespace polymath::loadman_driver
