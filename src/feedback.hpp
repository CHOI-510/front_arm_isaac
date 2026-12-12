#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace front_arm_isaac
{
using Clock = std::chrono::steady_clock;

struct Feedback
{
  std::vector<double> positions;
  Clock::time_point received;
};

inline std::optional<Feedback> map_feedback(
  const std::vector<std::string>& expected, const std::vector<std::string>& names,
  const std::vector<double>& positions, Clock::time_point now)
{
  if (names.size() != positions.size())
    return std::nullopt;
  Feedback sample{{}, now};
  for (const auto& joint : expected)
  {
    const auto entry = std::find(names.begin(), names.end(), joint);
    if (entry == names.end() || std::find(entry + 1, names.end(), joint) != names.end())
      return std::nullopt;
    const auto value = positions[std::distance(names.begin(), entry)];
    if (!std::isfinite(value))
      return std::nullopt;
    sample.positions.push_back(value);
  }
  return sample;
}

inline bool fresh(const std::optional<Feedback>& sample, Clock::time_point now)
{
  return sample && now - sample->received <= std::chrono::milliseconds(500);
}
}
