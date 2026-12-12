#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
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

constexpr int kDefaultTimeoutMs = 500;

inline bool fresh(const std::optional<Feedback>& sample, Clock::time_point now,
                  int timeout_ms = kDefaultTimeoutMs)
{
  return sample && now - sample->received <= std::chrono::milliseconds(timeout_ms);
}

// A repeated header stamp means the publisher re-sent a frozen frame (for example Isaac
// paused or stopped while a stale graph keeps publishing). stamp == 0 means "no stamp".
// A backwards jump is accepted (simulation reset) and reported through `rewound`.
inline bool is_new_stamp(std::optional<std::int64_t>& last, std::int64_t stamp_ns, bool& rewound)
{
  rewound = false;
  if (stamp_ns == 0)
    return true;
  if (last && stamp_ns == *last)
    return false;
  rewound = last && stamp_ns < *last;
  last = stamp_ns;
  return true;
}

inline bool within_limits(double value, double lower, double upper, double tolerance = 1e-6)
{
  return std::isfinite(value) && value >= lower - tolerance && value <= upper + tolerance;
}
}
