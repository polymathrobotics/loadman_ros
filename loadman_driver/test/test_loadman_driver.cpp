// Copyright (c) 2026-present Polymath Robotics, Inc. All rights reserved
// Proprietary. Any unauthorized copying, distribution, or modification of this software is strictly prohibited.

#include <cstdint>
#include <string>
#include <vector>

#include <catch2/catch_all.hpp>

#include "loadman_driver/loadman_driver.hpp"

using polymath::loadman_driver::PrintParser;
using polymath::loadman_driver::Reading;

namespace
{
std::vector<uint8_t> bytes(const std::string & text)
{
  return std::vector<uint8_t>(text.begin(), text.end());
}

// A print as captured from the AX142100A serial channel
const char PRINT[] = "\x0c\r\nLOAD        0 LB\r\nTOTAL -518882 LB\r\n";
}  // namespace

TEST_CASE("PrintParser decodes a captured print", "[loadman_driver]")
{
  PrintParser parser;
  const std::vector<Reading> readings = parser.parse(bytes(PRINT));
  REQUIRE(1 == readings.size());
  REQUIRE(0.0 == readings[0].load_kg);
  REQUIRE(-235360.916 == readings[0].total_kg);  // -518882 lb
}

TEST_CASE("PrintParser decodes prints split at any byte", "[loadman_driver]")
{
  const std::string stream = std::string(PRINT) + PRINT;
  for (size_t split = 0; split <= stream.size(); ++split) {
    PrintParser parser;
    std::vector<Reading> readings = parser.parse(bytes(stream.substr(0, split)));
    const std::vector<Reading> rest = parser.parse(bytes(stream.substr(split)));
    readings.insert(readings.end(), rest.begin(), rest.end());
    REQUIRE(2 == readings.size());
    REQUIRE(-235360.916 == readings[1].total_kg);
  }
}

TEST_CASE("PrintParser decodes several prints in one buffer", "[loadman_driver]")
{
  PrintParser parser;
  const std::vector<Reading> readings =
    parser.parse(bytes("LOAD 12 LB\r\nTOTAL 340 LB\r\nLOAD -5 LB\r\nTOTAL 335 LB\r\n"));
  REQUIRE(2 == readings.size());
  REQUIRE(5.443 == readings[0].load_kg);
  REQUIRE(154.221 == readings[0].total_kg);
  REQUIRE(-2.268 == readings[1].load_kg);
  REQUIRE(151.953 == readings[1].total_kg);
}

TEST_CASE("PrintParser converts every unit to kilograms", "[loadman_driver]")
{
  PrintParser parser;
  const std::vector<Reading> readings = parser.parse(bytes("LOAD 3 KG\r\nTOTAL 1 LB\r\nLOAD 1 LB\r\nTOTAL -2 KG\r\n"));
  REQUIRE(2 == readings.size());
  REQUIRE(3.0 == readings[0].load_kg);
  REQUIRE(0.454 == readings[0].total_kg);
  REQUIRE(0.454 == readings[1].load_kg);
  REQUIRE(-2.0 == readings[1].total_kg);
}

TEST_CASE("PrintParser waits for the whole TOTAL line", "[loadman_driver]")
{
  PrintParser parser;
  REQUIRE(parser.parse(bytes("LOAD 1 LB\r\nTOTAL 2 L")).empty());
  REQUIRE(1 == parser.parse(bytes("B\r\n")).size());
}

TEST_CASE("PrintParser ignores lines it does not understand", "[loadman_driver]")
{
  PrintParser parser;
  REQUIRE(parser.parse(bytes("TOTAL 5 LB\r\n")).empty());  // no LOAD before it
  REQUIRE(parser.parse(bytes("LOAD abc LB\r\nTOTAL 5 LB\r\n")).empty());
  REQUIRE(parser.parse(bytes("LOAD 1 OZ\r\nTOTAL 5 LB\r\n")).empty());
  REQUIRE(parser.parse(bytes("HELLO\r\n\r\n")).empty());
}

TEST_CASE("PrintParser recovers after an overlong line", "[loadman_driver]")
{
  PrintParser parser;
  REQUIRE(parser.parse(std::vector<uint8_t>(1000, 'x')).empty());
  REQUIRE(1 == parser.parse(bytes("\nLOAD 1 LB\r\nTOTAL 2 LB\r\n")).size());
}
