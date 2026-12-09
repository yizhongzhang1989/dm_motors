#pragma once
#include <cstdint>
#include <optional>

namespace completion_freshness {
// Archival delivery only. This does not replace the source or control guards.
constexpr uint64_t fresh_ns = 20'000'000;
constexpr uint64_t catchup_ns = 2'000'000;
constexpr unsigned catchup_records = 256;
struct Diagnostics {
  uint64_t attempts = 0, records = 0, recovered = 0, max_work_ns = 0;
};

template<class Clock, class Take>
bool check(std::optional<uint64_t>& last, Clock clock, Take take,
           Diagnostics& diagnostic) {
  const auto begin = clock();
  if (!last || *last > begin) return false;
  if (begin - *last < fresh_ns) return true;
  ++diagnostic.attempts;
  // The caller processes every record in order, including schema and sequence
  // checks and archival output. Never skip a stale prefix to find fresh data.
  for (unsigned n = 0; n < catchup_records; ++n) {
    const auto before = clock();
    if (before < begin || before - begin >= catchup_ns || !take()) return false;
    ++diagnostic.records;
    const auto now = clock();
    if (now < begin) return false;
    const auto elapsed = now - begin;
    if (elapsed > diagnostic.max_work_ns) diagnostic.max_work_ns = elapsed;
    if (elapsed >= catchup_ns || !last || *last > now) return false;
    if (now - *last < fresh_ns) {
      ++diagnostic.recovered;
      return true;
    }
  }
  return false;
}
}
