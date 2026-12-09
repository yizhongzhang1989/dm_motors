#include "native_completion_freshness.hpp"
#include <deque>
#include <iostream>
#include <stdexcept>
using namespace completion_freshness;
void require(bool value) { if (!value) throw std::runtime_error("freshness regression"); }
int main() {
  unsigned checks = 0;
  auto run = [&](uint64_t age, std::deque<uint64_t> queue, uint64_t cost,
                 bool expected, unsigned consumed) {
    uint64_t now = 1'000'000'000;
    std::optional<uint64_t> last = now - age;
    Diagnostics d;
    unsigned took = 0;
    const bool result = check(last, [&]{ return now; }, [&] {
      if (queue.empty()) return false;
      now += cost; last = queue.front(); queue.pop_front(); ++took; return true;
    }, d);
    require(result == expected && took == consumed && d.records == consumed);
    require(d.recovered == (expected && consumed ? 1u : 0u)); ++checks;
  };
  run(fresh_ns - 1, {}, 0, true, 0);
  run(fresh_ns, {}, 0, false, 0);
  run(fresh_ns + 1, {}, 0, false, 0);
  // A21ms serialization/descheduling pause with a complete queued prefix.
  run(21'000'000, {980'000'000, 981'000'000}, 10'000, true, 2);
  // Old traffic alone cannot turn an outage into fresh evidence.
  run(21'000'000, {978'000'000, 979'000'000}, 10'000, false, 2);
  run(21'000'000, {1'000'000'000}, catchup_ns - 1, true, 1);
  run(21'000'000, {1'000'000'000}, catchup_ns, false, 1);
  run(21'000'000, {1'000'000'000}, catchup_ns + 1, false, 1);
  run(21'000'000, {1'000'000'001}, 0, false, 1);
  run(21'000'000, std::deque<uint64_t>(257, 978'000'000), 0, false, 256);
  Diagnostics d; std::optional<uint64_t> last;
  auto unused = []()->bool { throw std::runtime_error("unexpected take"); };
  require(!check(last, []{ return 1'000'000'000ULL; }, unused, d)); ++checks;
  last = 1'000'000'001;
  require(!check(last, []{ return 1'000'000'000ULL; }, unused, d)); ++checks;
  last = 978'000'000;
  bool propagated = false;
  try { check(last, []{ return 1'000'000'000ULL; }, []()->bool {
    throw std::runtime_error("dispatch gap"); }, d); }
  catch (const std::runtime_error& e) { propagated = std::string(e.what()) == "dispatch gap"; }
  require(propagated); ++checks;
  std::cout << checks << " freshness checks passed\n";
}
