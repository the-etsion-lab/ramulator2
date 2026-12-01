#include <iostream>
#include <iomanip>
#include <map>
#include "frontend/impl/processor/simpleO3/llc.h"

namespace Ramulator {

SimpleO3LLC::SimpleO3LLC(int latency, int size_bytes, int linesize_bytes, int associativity, int num_mshrs, CoWsCache* cows_cache):
m_latency(latency), m_cows_cache(cows_cache), m_size_bytes(size_bytes), m_linesize_bytes(linesize_bytes), m_associativity(associativity), m_num_mshrs(num_mshrs) {
  m_logger = Logging::create_logger("SimpleO3LLC");

  m_set_size = m_size_bytes / (m_linesize_bytes * m_associativity);
  s_llc_effective_bytes = m_size_bytes;   // WI-010: no carve-out unless set_carveout() is called
  // WI-005: the index is taken with a mask (sets-1), so the set count must be a power of two and the capacity exact;
  // e.g. 2MB/core with associativity 7 would silently use a garbage mask. For 7 ways use 1792KB/core.
  if (m_set_size <= 0 || (m_set_size & (m_set_size - 1)) != 0 ||
      (int64_t)m_set_size * m_linesize_bytes * m_associativity != m_size_bytes) {
    throw std::runtime_error(fmt::format("SimpleO3LLC: {} bytes / ({}B x {} ways) = {} sets is not an exact power of two",
                                         m_size_bytes, m_linesize_bytes, m_associativity,
                                         (double)m_size_bytes / (m_linesize_bytes * m_associativity)));
  }
  std::cerr << "# SimpleO3LLC: bytes=" << m_size_bytes << " sets=" << m_set_size << " ways=" << m_associativity << std::endl;
  m_index_mask = m_set_size - 1;
  m_index_offset = calc_log2(m_linesize_bytes);
  m_tag_offset = calc_log2(m_set_size) + m_index_offset;

  DEBUG_LOG(DSIMPLEO3LLC, m_logger, "Index mask: {0:x}", m_index_mask);
  DEBUG_LOG(DSIMPLEO3LLC, m_logger, "Index offset: {}",  m_index_offset);
  DEBUG_LOG(DSIMPLEO3LLC, m_logger, "Tag offset: {}",    m_tag_offset);
};

// WI-010: remove `lines` LLC lines (CoWs cache stored in the LLC). Every set loses lines/sets ways; the remaining R = lines mod
// sets sets lose one more, spread uniformly and deterministically: set i loses the extra way iff floor((i+1)R/S) > floor(iR/S).
// Must be called before any LLC access (checked).
// WI-018: layout page_aligned takes the R reduced sets in whole groups of group_sets consecutive sets (one DRAM page's lines:
// the set index starts at the line offset, so a page's lines map to group_sets consecutive sets). G = sets/group_sets groups,
// Rg = R/group_sets reduced groups, spread with the same rule at group level: group g is reduced iff floor((g+1)Rg/G) > floor(g Rg/G).
void SimpleO3LLC::set_carveout(int64_t lines, const std::string& mode, const std::string& layout, int64_t group_sets) {
  bool empty = m_mshrs.empty();
  for (const auto& [idx, s] : m_cache_sets) {
    empty = empty && s.empty();
  }
  if (!empty) {
    throw std::runtime_error("SimpleO3LLC::set_carveout: the LLC must be empty when the carve-out is applied");
  }
  m_carve_full_ways = (int)(lines / m_set_size);
  m_carve_rem_sets = lines % m_set_size;
  m_carve_lines = lines;
  if (m_carve_full_ways + (m_carve_rem_sets ? 1 : 0) >= m_associativity) {
    throw std::runtime_error(fmt::format("SimpleO3LLC: carve-out of {} lines leaves no way in some sets ({} ways x {} sets)",
                                         lines, m_associativity, m_set_size));
  }
  if (layout == "page_aligned") {
    if (group_sets <= 0 || (group_sets & (group_sets - 1)) != 0 || m_set_size % group_sets != 0 || m_carve_rem_sets % group_sets != 0) {
      throw std::runtime_error(fmt::format("SimpleO3LLC: page_aligned carve-out needs the reduced sets ({}) and the sets ({}) to be "
                                           "multiples of the group size ({})", m_carve_rem_sets, m_set_size, group_sets));
    }
    m_carve_page_aligned = true;
    m_carve_group_sets = group_sets;
  } else if (layout != "interleaved") {
    throw std::runtime_error(fmt::format("SimpleO3LLC: unknown carve-out layout {}", layout));
  }
  s_llc_carveout_lines = lines;
  s_llc_effective_bytes = (int64_t)m_size_bytes - lines * m_linesize_bytes;
  std::cerr << "# LLC carve-out (" << mode << "): lines=" << lines << " (" << m_carve_full_ways << " full ways + 1 way in "
            << m_carve_rem_sets << " of " << m_set_size << " sets), effective LLC bytes=" << s_llc_effective_bytes
            << " of " << m_size_bytes << std::endl;
  if (m_carve_page_aligned) {
    std::cerr << "# LLC carve-out layout page_aligned: P=" << m_carve_group_sets << " sets per DRAM page; "
              << m_carve_rem_sets / m_carve_group_sets << " of " << m_set_size / m_carve_group_sets
              << " groups of " << m_carve_group_sets << " consecutive sets" << std::endl;
  }
}

int SimpleO3LLC::assoc_of(int set_index) const {
  if (m_carve_lines == 0) {
    return m_associativity;
  }
  int64_t i = set_index, S = m_set_size, R = m_carve_rem_sets;
  if (m_carve_page_aligned) {   // WI-018: the same rule over groups of m_carve_group_sets consecutive sets
    i /= m_carve_group_sets; S /= m_carve_group_sets; R /= m_carve_group_sets;
  }
  int extra = ((i + 1) * R / S > i * R / S) ? 1 : 0;
  return m_associativity - m_carve_full_ways - extra;
}

void SimpleO3LLC::tick() {
  m_clk++;

  // Check pending lines in cows cache and update their status.
  if(m_cows_cache != nullptr) {
    m_cows_cache->check_pending_lines(m_clk);
    if (m_cows_cache->m_real_table) m_cows_cache->issue_table_requests(m_memory_system);   // WI-019
  }

  // Send miss requests to the memory system when LLC latency is met
  // TODO: Optimization by assuming in-order issue?
  auto it = m_miss_list.begin();
  while (it != m_miss_list.end()) {
    // WI-019 R1: in real mode no entry may carry a latency derived from NOT_READY
    if (m_cows_cache && m_cows_cache->m_real_table && it->first > m_clk + (1 << 20))
      throw std::runtime_error("WI-019 R1: a miss-list entry carries a latency derived from NOT_READY");
    if (m_clk >= it->first && (!it->tok || it->tok->done)) {
      it->tok.reset();   // WI-019: the table read completed; no speculation before it (D-34)
      it->second.llc2mc = m_clk;
      it->second.mc2llc = m_clk; // this field will be updated when the request arrives at LLC from MC. We set it here since not all requests are sent back to us.
      if (!m_memory_system->send(it->second)) {
        // request was not enqueued in the memory system. Try again in the next cycle.
        it++;
      }
      else {
        // request enqueued in the memory system. Remove it from the miss list.
        it = m_miss_list.erase(it);
      }
    } else {
      it++;
    }
  }

  // call hit request callback when LLC latency is met
  auto hit = m_hit_list.begin();
  while (hit != m_hit_list.end()) {
    if (m_clk >= hit->first) {
      std::vector<Request> _req_v{hit->second};
      m_receive_requests[hit->second.addr] = _req_v;

      hit->second.callback(hit->second);
      hit = m_hit_list.erase(hit);
    }
    else {
      hit++;
    }
  }
};

bool SimpleO3LLC::send(Request req) {
  req.core2llc = m_clk;
  CacheSet_t& set = get_set(req.addr);

#if 0
  if((s_llc_read_access + s_llc_write_access) % 100000 == 0) {
      YOAV("Total llc accesses %d (read=%d, write=%d)", s_llc_read_access+s_llc_write_access, s_llc_read_access, s_llc_write_access);
  }
#endif

  if (req.type_id == Request::Type::Read) {
    s_llc_read_access++;
  } else if (req.type_id == Request::Type::Write) {
    s_llc_write_access++;
  }

  if (auto line_it = check_set_hit(set, req.addr); line_it != set.end()) {
    // Hit in the set
    DEBUG_LOG(DSIMPLEO3LLC, m_logger,
    "[Clk={}] Request Source: {}, Type: {}, Addr: {}, Index: {}, Tag: {}. Hit, will finish at Clk={}",
    m_clk, req.source_id, req.type_id, req.addr, get_index(req.addr), get_tag(req.addr), m_clk, m_clk + m_latency);

    // Update the LRU status
    Line newline = {req.addr, get_tag(req.addr), line_it->dirty || (req.type_id == Request::Type::Write), true};
    set.push_back(newline);
    set.erase(line_it);

    // Yoav: update cows cache on hit
    uint32_t cows_latency = 0;
    bool cows_hit = false;
    if(m_cows_cache != nullptr) {
      // The cows cache needs to be updated on a write hit (update block map)
      // DONT ACCESS COWS CACHE ON HITS
      //       std::tie(cows_hit, cows_latency) = m_cows_cache->llc_hit(req.addr, (req.type_id == Request::Type::Write), m_clk, total_misses());
      s_llc_total_cows_latency += cows_latency;
    }

    req.cache_status = Request::CacheStatus::Hit;

    // Add to the hit list to callback when finished
    m_hit_list.push_back(std::make_pair(m_clk + m_latency + cows_latency, req));
//    if(m_hit_list.size() > 10) {
//      printf("*********** m_hit_list.size()=%lu\n", m_hit_list.size());
//    }
    return true;

  } else {

    // Miss in the set
    DEBUG_LOG(DSIMPLEO3LLC, m_logger,
    "[Clk={}] Request Source: {}, Type: {}, Addr: {}, Index: {}, Tag: {}. Miss.",
    m_clk, req.source_id, req.type_id, req.addr, get_index(req.addr), get_tag(req.addr), m_clk, m_clk + m_latency
    );

    bool dirty = (req.type_id == Request::Type::Write);
    if (req.type_id == Request::Type::Write) {
      req.type_id = Request::Type::Read;
    }

    // MSHR lookup
    auto mshr_it = check_mshr_hit(req.addr);

    // MSHR miss and MSHR full? stall the request.
    // We do not count this as an LLC miss since the request cannot be sent to the memory system yet.
    if ((mshr_it == m_mshrs.end()) && (m_mshrs.size() == m_num_mshrs)) {
      DEBUG_LOG(DSIMPLEO3LLC, m_logger,  "No MSHR entry available.", m_clk);
      s_llc_mshr_unavailable++;
      if (req.source_id >= 0 && req.source_id < (int)s_mshr_unavail_core.size()) s_mshr_unavail_core[req.source_id]++;   // WI-032


//      printf("LLC: No MSHR entry available. clk=%lu\n", m_clk);
      return false;
    }

    // MSHR hit processing: add the request to the MSHR entry and return
    if (mshr_it != m_mshrs.end()) {
      DEBUG_LOG(DSIMPLEO3LLC, m_logger,  "MSHR Hit.", m_clk);

      // count LLC miss (secondary miss, merged into an MSHR)
      count_llc_miss(req);
      s_llc_mshr_merges++;

      req.cache_status = Request::CacheStatus::HalfMiss;

      // Add new req to MSHR_requests
      m_receive_requests[mshr_it->first].push_back(req);

      mshr_it->second->dirty = dirty || mshr_it->second->dirty;
      return true;
    }

    // WI-004 D7: check for an available LLC line *before* consulting the CoWs cache, so a request that must be retried
    // (no ready line in the set) has not mutated CoWs state or been counted.
    bool line_available = false;
    if ((int)set.size() < assoc_of(get_index(req.addr))) {   // WI-010: per-set associativity after a carve-out
      line_available = true;
    } else {
      for (const auto& line : set) {
        if (line.ready) {
          line_available = true;
        }
      }
    }
    if (!line_available) {
      DEBUG_LOG(DSIMPLEO3LLC, m_logger,  "No cache line available in the set.", m_clk);
      s_llc_retry_no_line++;
      return false;
    }

    // check cows_cache before we allocate a new line, since line allocation in cows_cache can also fail
    // Yoav: is the dram page translation available in the cows cache?
    uint32_t cows_latency = 0;
    bool cows_miss = false;
    CoWsCache::TokenPtr fill_tok;   // WI-019 review B1: taken right after llc_miss, before allocate_line can evict (llc_evict reuses the slot)
    if(m_cows_cache != nullptr) {
      bool cows_miss_not_handled = false;
      // WI-004 D2: pass the original request type (req was converted Write->Read above); used for stats only
      m_cows_cache->m_loc_core = req.source_id;   // WI-033 (stats only)
      m_cows_cache->m_loc_tag = req.trace_tag;    // WI-038 (stats only)
      std::tie(cows_miss, cows_latency, cows_miss_not_handled) = m_cows_cache->llc_miss(req.addr, dirty, m_clk, total_misses());
      fill_tok = m_cows_cache->take_last_token();
      if(cows_miss_not_handled) {
        // cannot allocate line in cows cache (e.g., all lines in the set are pending). The core retries later;
        // WI-004 D6: the LLC miss is counted only when the request is accepted.
        s_llc_retry_cows_not_handled++;
        return false;
      }

      s_llc_total_cows_latency += cows_latency;
    }

    // WI-004 D6: count the (primary) LLC miss once, now that the request is accepted
    count_llc_miss(req);
    s_llc_mshr_allocs++;

    // Allocate a new cache line
    auto newline_it = allocate_line(set, req.addr);
    if (newline_it == set.end()) {
      // Should this happen?
      throw std::runtime_error("Failed to allocate new line when there is available entry.");
      return false;
    }
    newline_it->dirty = dirty;

    // update request status
    if(cows_miss) {
      req.cache_status = Request::CacheStatus::CowsMiss;
    }
    else {
      req.cache_status = Request::CacheStatus::Miss;
    }

    // end the current MSHR utilization period (before push_back)
    s_stats_mshr_utilization.push_back(std::make_tuple(m_clk, m_clk - s_last_mshr_change_clk, m_mshrs.size()));
    s_last_mshr_change_clk = m_clk;

    // Add to MSHR entries
    m_mshrs.push_back(std::make_pair(req.addr, newline_it));
    // Add Request to MSHR_requests
    std::vector<Request> _req_v{req};
    m_receive_requests[req.addr] = _req_v;

//    printf("LLC: MSHR New. (mshr.size=%lu). clk=%lu\n", m_mshrs.size(), m_clk);

    // Add to the miss request list
    // WI-013: a fill of an unwritten block of a renamed page reads the source row (the MSHR keeps the own address)
    Request to_mem = req;
    if (m_cows_cache != nullptr) {
      m_cows_cache->maybe_redirect(to_mem, dirty);   // dirty: an L2 writeback that missed = write-allocate fill
    }
    if (m_cows_cache != nullptr) {   // WI-019: the fill waits on its table read (real mode); count data requests in the table region
      m_cows_cache->count_data_addr(to_mem.addr);
      if (fill_tok) fill_tok->waiters++;   // review M1: counted at attach
    }
    m_miss_list.push_back({m_clk + m_latency + cows_latency, to_mem, fill_tok});

    return true;
  }
};

void SimpleO3LLC::receive(Request& req) {
  if (req.is_cows_table)   // WI-019 review R2/R7(g): table reads complete at the CoWs token, never here
    throw std::runtime_error("WI-019 R2: a CoWs table read was routed to SimpleO3LLC::receive()");
  req.mc2llc = m_clk;
  if (req.orig_addr != -1) {   // WI-013: back to the LLC-side address for MSHR matching
    req.addr = req.orig_addr;
    req.orig_addr = -1;
  }

  Clk_t dram_read_latency =
    (req.cache_status == Request::CacheStatus::Miss ||
     req.cache_status == Request::CacheStatus::CowsMiss)
     ? req.mc2llc - req.llc2mc
     : 0;

  if(dram_read_latency > 1000000) {
    printf("High latency: %lu cycles for addr=%#lx (req.mc2llc=%lu, req.llc2mc=%lu)\n",
      dram_read_latency, req.addr, req.mc2llc, req.llc2mc);
  }

  if(dram_read_latency != 0) {
      s_avg_dram_read_lat_sum += dram_read_latency;
      s_avg_dram_read_lat_cnt++;
      s_stats_dram_latency.push_back(std::make_tuple(req.addr, dram_read_latency));
  }

  auto it = std::find_if(
    m_mshrs.begin(), m_mshrs.end(),
    [&req, this](MSHREntry_t mshr_entry) { return (align(mshr_entry.first) == align(req.addr)); }
  );


  DEBUG_LOG(DSIMPLEO3LLC, m_logger, "[Clk={}] Request {} received.", m_clk, req.addr);

  if (it != m_mshrs.end()) {
    // end the current MSHR utilization period (before erase)
    s_stats_mshr_utilization.push_back(std::make_tuple(m_clk, m_clk - s_last_mshr_change_clk, m_mshrs.size()));
    s_last_mshr_change_clk = m_clk;

    it->second->ready = true;
    m_mshrs.erase(it);
//    printf("LLC: MSHR Entry removed. (mshr.size=%lu). clk=%lu\n", m_mshrs.size(), m_clk);
  }
};

SimpleO3LLC::CacheSet_t& SimpleO3LLC::get_set(Addr_t addr) {
  int set_index = get_index(addr);
  if (m_cache_sets.find(set_index) == m_cache_sets.end()) {
    m_cache_sets.insert(make_pair(set_index, std::list<Line>()));
  }
  return m_cache_sets[set_index];
}

SimpleO3LLC::CacheSet_t::iterator SimpleO3LLC::allocate_line(CacheSet_t& set, Addr_t addr) {
  // Check if we need to evict any line
  if (need_eviction(set, addr)) {
    // Get a victim to evict
    auto victim = std::find_if(set.begin(), set.end(), [this](Line line) { return line.ready; });
    if (victim == set.end())
      return victim;  // doesn't exist a line that's already unlocked in each level
    evict_line(set, victim);
  }

  // Allocate new cache line and return an iterator to it
  set.push_back({addr, get_tag(addr)});
  return --set.end();
}

bool SimpleO3LLC::need_eviction(const CacheSet_t& set, Addr_t addr) {
  if (std::find_if(set.begin(), set.end(),
            [addr, this](Line l) { return (get_tag(addr) == l.tag); })
      != set.end()) {
    // Due to MSHR, the program can't reach here. Just for checking
    assert(false);
    return false;
  }
  else {
    if ((int)set.size() < assoc_of(get_index(addr))) {   // WI-010: per-set associativity after a carve-out
      return false;
    } else {
      return true;
    }
  }
}

void SimpleO3LLC::evict_line(CacheSet_t& set, CacheSet_t::iterator victim_it) {
  DEBUG_LOG(DSIMPLEO3LLC, m_logger,  "Evicting {}.", victim_it->addr);
  s_llc_eviction++;

  // Generate writeback request if victim line is dirty
  if (victim_it->dirty) {
    // Yoav: if the line is dirty, we need to consult the cows_cache about the target address
    bool cows_miss = false;
    uint32_t cows_latency = 0;
    bool cows_miss_not_handled = false;
    if(m_cows_cache != nullptr) {
      m_cows_cache->m_loc_core = -1;   // WI-033 (stats only): the write-back stream
      m_cows_cache->m_loc_tag = 0;     // WI-038
      std::tie(cows_miss, cows_latency, cows_miss_not_handled) = m_cows_cache->llc_evict(victim_it->addr, victim_it->dirty, m_clk, total_misses());
      // WI-004 C1: if the CoWs entry cannot be installed (all ways pending), llc_evict still updates the table entry and
      // returns the table-fetch latency; the writeback cannot be retried, so it proceeds after that latency.
      s_llc_total_cows_latency += cows_latency;
    }

    Request writeback_req(victim_it->addr, Request::Type::Write);
    if (m_cows_cache != nullptr && m_cows_cache->m_pair_stats) m_cows_cache->tag_pair(writeback_req);   // WI-040 (stats only)
    CoWsCache::TokenPtr tok;
    if (m_cows_cache != nullptr) {   // WI-019: the writeback waits on the entry's (or the C1 update's) table read
      tok = m_cows_cache->take_last_token();
      m_cows_cache->count_data_addr(writeback_req.addr);
      if (tok) tok->waiters++;   // review M1
    }
    m_miss_list.push_back({m_clk + m_latency + cows_latency, writeback_req, tok});

    DEBUG_LOG(DSIMPLEO3LLC, m_logger,  "Writeback Request will be issued at Clk={}.", m_clk + m_latency + cows_latency);
  }

  set.erase(victim_it);
}


SimpleO3LLC::CacheSet_t::iterator SimpleO3LLC::check_set_hit(CacheSet_t& set, Addr_t addr) {
  auto line_it = std::find_if(set.begin(), set.end(), [addr, this](Line l){return (l.tag == get_tag(addr));});
  if (!line_it->ready) {
    return set.end();
  } else {
    return line_it;
  }
}

SimpleO3LLC::MSHR_t::iterator SimpleO3LLC::check_mshr_hit(Addr_t addr) {
  auto mshr_it =
    std::find_if(
      m_mshrs.begin(), m_mshrs.end(),
      [addr, this](MSHREntry_t mshr_entry) { return (align(mshr_entry.first) == align(addr)); }
    );
  return mshr_it;
}

void SimpleO3LLC::serialize(std::string serialization_filename) {
  std::ofstream serialization_file;
  serialization_file.open(serialization_filename, std::ios::out);

  serialization_file << "index,addr,tag,dirty" << std::endl;
  for (auto it1 = m_cache_sets.begin(); it1 != m_cache_sets.end(); it1++) {
    for (auto it2 = it1->second.begin(); it2 != it1->second.end(); it2++) {
      serialization_file << it1->first << "," << it2->addr << "," << it2->tag << "," << it2->dirty << std::endl;
    }
  }
  serialization_file.close();
}

void SimpleO3LLC::deserialize(std::string serialization_filename) {
  std::ifstream serialization_file;
  serialization_file.open(serialization_filename, std::ios::out);

  std::string file_line;
  std::getline(serialization_file, file_line); // Skip the first line, which is the header
  while (std::getline(serialization_file, file_line)) {
    std::string index_str = file_line.substr(0, file_line.find(","));
    file_line = file_line.substr(file_line.find(",") + 1);
    std::string addr_str = file_line.substr(0, file_line.find(","));
    file_line = file_line.substr(file_line.find(",") + 1);
    std::string tag_str = file_line.substr(0, file_line.find(","));
    file_line = file_line.substr(file_line.find(",") + 1);
    std::string dirty_str = file_line.substr(0, file_line.find(","));

    int index = std::stoi(index_str);
    Addr_t addr = std::stoll(addr_str);
    Addr_t tag = std::stoll(tag_str);
    bool dirty = std::stoi(dirty_str);
    if(m_cache_sets.find(index) == m_cache_sets.end()){
      m_cache_sets.insert({index, std::list<SimpleO3LLC::Line>()});
    }
    m_cache_sets[index].push_back({addr, tag, dirty, 1});
  }
  serialization_file.close();
}

void SimpleO3LLC::dump_llc() {
  /**
   * @brief dumps the LLC cache to the console
   *
   */
  std::cout << "Dumping LLC" << std::endl;
  std::cout << "index,addr,tag,dirty,ready" << std::endl;
  for (auto it1 = m_cache_sets.begin(); it1 != m_cache_sets.end(); it1++) {
    for (auto it2 = it1->second.begin(); it2 != it1->second.end(); it2++) {
      std::cout << it1->first << "," << it2->addr << "," << it2->tag << "," << it2->dirty << "," << it2->ready << std::endl;
    }
  }
}

void SimpleO3LLC::dump_dram_read_latency_samples()
{
  std::ofstream of;  // WI-005 (D-28): raw per-request samples only if m_dump_raw_latency; the -cdf files are always written
  if (m_dump_raw_latency) of.open(m_stats_name + ".dram-read-latency");
  std::map<Clk_t, size_t> latency_histogram;

  of << "# Total dram read latency [addr\t\t\tlatency]" << std::endl;

  for (const auto& it : s_stats_dram_latency) {
      auto [addr, latency] = it;
      latency_histogram[latency]++;

      of << std::hex << "0x" << addr << "\t\t\t" << std::dec << latency << std::endl;
  }
  of.close();

  of = std::ofstream(m_stats_name + ".dram-read-latency-cdf");
  of << "# Total dram read latency [latency\t\t\tPDF\t\t\tCDF]" << std::endl;
  of << std::fixed << std::setprecision(4);
  of << 0 << "\t\t\t" << 0.0 << "\t\t\t" << 0.0 << std::endl;

  size_t cumulative_count = 0;
  const size_t total_count = s_stats_dram_latency.size();
  for (const auto& [latency, count] : latency_histogram) {
      cumulative_count += count;

      const double pdf = total_count == 0 ? 0.0 : static_cast<double>(count) / total_count;
      const double cdf = total_count == 0 ? 0.0 : static_cast<double>(cumulative_count) / total_count;

      of << latency << "\t\t\t" << pdf << "\t\t\t" << cdf << std::endl;
  }

  of.close();
}

void SimpleO3LLC::dump_total_read_latency_samples()
{
  std::ofstream of;  // WI-005 (D-28): raw per-request samples only if m_dump_raw_latency; the -cdf files are always written
  if (m_dump_raw_latency) of.open(m_stats_name + ".total-read-latency");
  std::map<Clk_t, size_t> latency_histogram;

  of << "# Total read latency [addr\t\t\tlatency]" << std::endl;

  for (const auto& it : s_stats_read_latencies) {
      auto [addr, latency] = it;
      latency_histogram[latency]++;

      of << std::hex << "0x" << addr << "\t\t\t" << std::dec << latency << std::endl;
  }
  of.close();

  of = std::ofstream(m_stats_name + ".total-read-latency-cdf");
  of << "# Total read latency\t\t\tPDF\t\t\tCDF" << std::endl;
  of << std::fixed << std::setprecision(4);
  of << 0 << "\t\t\t" << 0.0 << "\t\t\t" << 0.0 << std::endl;

  size_t cumulative_count = 0;
  const size_t total_count = s_stats_read_latencies.size();
  for (const auto& [latency, count] : latency_histogram) {
      cumulative_count += count;

      const double pdf = total_count == 0 ? 0.0 : static_cast<double>(count) / total_count;
      const double cdf = total_count == 0 ? 0.0 : static_cast<double>(cumulative_count) / total_count;

      of << latency << "\t\t\t" << pdf << "\t\t\t" << cdf << std::endl;
  }

  of.close();
}

void SimpleO3LLC::dump_total_read_miss_latency_samples()
{
  std::map<Clk_t, size_t> latency_histogram;
  std::ofstream of;  // WI-005 (D-28): raw per-request samples only if m_dump_raw_latency; the -cdf files are always written
  if (m_dump_raw_latency) of.open(m_stats_name + ".total-read-miss-latency");

  of<<"# Total read miss latency [addr, latency, miss type (M=Miss, CM=CoWs Miss, HM=HalfMiss)]"<<std::endl;
  for(auto it : s_stats_read_miss_latencies) {
      auto [addr, latency, miss_type] = it;
      latency_histogram[latency]++;

      auto miss_type_str = "Unknown";
      if(miss_type == Request::CacheStatus::Miss) {
        miss_type_str = "M";
      }
      else if(miss_type == Request::CacheStatus::CowsMiss) {
        miss_type_str = "CM";
      }
      else if(miss_type == Request::CacheStatus::HalfMiss) {
        miss_type_str = "HM";
      }
      of<<std::hex<<"0x"<<addr<<"\t\t\t"<<std::dec<<latency<<"\t\t\t"<<miss_type_str<<std::endl;
  }
  of.close();

  of = std::ofstream(m_stats_name + ".total-read-miss-latency-cdf");
  of << "# Total read miss latency\t\t\tPDF\t\t\tCDF" << std::endl;
  of << std::fixed << std::setprecision(4);
  of << 0 << "\t\t\t" << 0.0 << "\t\t\t" << 0.0 << std::endl;

  size_t cumulative_count = 0;
  const size_t total_count = s_stats_read_miss_latencies.size();
  for (const auto& [latency, count] : latency_histogram) {
      cumulative_count += count;

      const double pdf = total_count == 0 ? 0.0 : static_cast<double>(count) / total_count;
      const double cdf = total_count == 0 ? 0.0 : static_cast<double>(cumulative_count) / total_count;

      of << latency << "\t\t\t" << pdf << "\t\t\t" << cdf << std::endl;
  }

  of.close();

}

void SimpleO3LLC::dump_mshr_utilization()
{
  Clk_t mshr_period[m_num_mshrs] = {0};
  Clk_t total_cycles = 0;

  dump_raw_stats(s_stats_mshr_utilization,
                 m_stats_name + ".mshr-raw-utilization",
                 "# MSHR utilization [clk, duration, size]",
                 formatter_3tuple);

  {
    for(auto it : s_stats_mshr_utilization) {
        auto [clk, duration, size] = it;

        assert(size < m_num_mshrs);
        mshr_period[size] += duration;
        total_cycles += duration;
    }

    auto of = std::ofstream(m_stats_name + ".mshr-cdf-utilization");

    of<<"# MSHR utilization [mshr_util, cycles, frac, cdf]"<<std::endl;
    of << std::fixed << std::setprecision(3);
    Clk_t cumulative_cycles = 0;
    for(int i=0; i<m_num_mshrs; i++) {
      float frac = (1.0*mshr_period[i]) / total_cycles;
      cumulative_cycles += mshr_period[i];
      float cdf = (1.0*cumulative_cycles) / total_cycles;

      of<<i<<"\t\t\t"<<mshr_period[i]<<"\t\t\t"<<frac<<"\t\t\t"<<cdf<<std::endl;
    }
    of.close();

  }
}

void SimpleO3LLC::fini()
{
  dump_dram_read_latency_samples();
  dump_total_read_latency_samples();
  dump_total_read_miss_latency_samples();
  dump_mshr_utilization();
}

}        // namespace Ramulator
