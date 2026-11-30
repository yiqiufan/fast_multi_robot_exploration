#pragma once

#include <algorithm>
#include <cstdint>

namespace fame_runtime {
// Reserve overlap on short splines while keeping the configured lead on long ones.
// An expired predecessor has no admissible future splice.
inline int64_t splice_time_ns(int64_t now, int64_t lead, int64_t active_end) {
  if (active_end <= now) return now;
  return now + std::min(lead, (active_end - now) / 2);
}
}  // namespace fame_runtime
