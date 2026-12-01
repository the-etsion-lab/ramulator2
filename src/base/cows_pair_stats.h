#ifndef RAMULATOR_BASE_COWS_PAIR_STATS_H
#define RAMULATOR_BASE_COWS_PAIR_STATS_H
// WI-040 (stats only, default off): row "pair conflicts" of CoWs page pairs (a renamed page's own row and its same-bank source row).
// One process-wide object: the frontend enables it (cows_pair_stats) and samples it; every DRAM controller counts into it.
#include <array>
#include <cstdint>
#include <vector>
namespace Ramulator {
struct CowsPairStats {
  // first-command row class of all requests / of CoWs-tagged requests; ACTs of tagged requests; pair conflicts at the tagged request's own ACT
  // (last ACT row of the bank == the request's pair row), split by the request's first-command class (conflict = the pair row was still open).
  enum { ALL_HIT, ALL_CONF, ALL_MISS, COWS_HIT, COWS_CONF, COWS_MISS, COWS_ACT, PAIR_ACT, PAIR_ACT_CONF, N };
  bool on = false;
  std::vector<std::array<uint64_t, N>> slots;   // slot 0 = source -1 (write-backs, table and other untagged-core requests), slot c+1 = core c
  std::array<uint64_t, N>& slot(int src) {
    size_t i = src < 0 ? 0 : (size_t)src + 1;
    if (i >= slots.size()) slots.resize(i + 1, std::array<uint64_t, N>{});
    return slots[i];
  }
};
inline CowsPairStats& cows_pair_stats() { static CowsPairStats s; return s; }
}   // namespace Ramulator
#endif
