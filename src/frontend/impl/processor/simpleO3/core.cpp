#include <filesystem>
#include <iostream>
#include <fstream>
#include <regex>

#include <spdlog/spdlog.h>

#include "base/exception.h"
#include "base/utils.h"
#include "frontend/impl/processor/simpleO3/core.h"
#include "frontend/impl/processor/simpleO3/llc.h"
#include "base/cows_pair_stats.h"

namespace Ramulator {

namespace fs = std::filesystem;

uint32_t SimpleO3Core::Trace::dram_page_bytes = 8192;

SimpleO3Core::Trace::Trace(std::string file_path_str, bool cows_accel_zero_page) {
  m_file_path_str = file_path_str;
  m_cows_accel_zero_page = cows_accel_zero_page;

  // search for app ID
  std::vector<std::string> path_tokens;

  tokenize(path_tokens, file_path_str, ":");
  auto num_path_tokens = path_tokens.size();

  if(num_path_tokens != 1 && num_path_tokens != 2) {
    throw ConfigurationError("Badly formatted trace path {}!", file_path_str);
  }
  if(num_path_tokens == 2) {
    m_asid = std::stoll(path_tokens[1]);
    if(!is_valid_asid(m_asid))
      throw ConfigurationError("Bad ASID {} in trace_path {}!", m_asid, file_path_str);
  }

  printf("# Loading trace file %s with asid %ld (0x%lx)\n",
         path_tokens[0].c_str(), m_asid, m_asid);

  fs::path trace_path(path_tokens[0]);
  if (!fs::exists(trace_path)) {
    throw ConfigurationError("Trace {} does not exist!", file_path_str);
  }

  const std::string IN_UTIL = "zstdcat";
  std::string in_cmd = IN_UTIL + " " + path_tokens[0];
  m_trace_file = std::make_unique<PopenIstream>(in_cmd);
}

bool SimpleO3Core::Trace::read_next_inst()
{
  std::string line;

  while(m_trace_file.get() != nullptr && !m_trace_file->fail()) {
      std::getline(*m_trace_file, line);
      m_trace_nline++;

//      fprintf(stderr, "line[%lu]='%s' (size=%lu) m_trace_file->fail=%d m_trace_file->eof=%d\n", m_trace_nline, line.c_str(), line.size(), m_trace_file->fail(), m_trace_file->eof());

      // leave loop once we found a non-blank line (check for specific case to reduce parsing overhead)
      if(line.size()!=0 && !(line[0]=='\n' && line.size()==1))
        break;
  }

  if((line.size() == 0) && m_trace_file->fail()) {
      return false; // end of file
  }

  std::vector<std::string> tokens;

  // get inst type and remove comments (try to avoid regexp since it seems to run slower)
  size_t type_pos = line.find("(");
  bool is_write_inject = (line[type_pos+1] == 'W' && line[type_pos+1] == 'I');

  // if it's a zero page copy instruction and we're accelerating that, skip the rest of the parsing
  if(!(is_write_inject && m_cows_accel_zero_page)) {
    size_t comment_pos;
    uint8_t tag = 0;   // WI-038 (stats only): classify the type comment before it is cut
    if (size_t h = line.find('#'); h != std::string::npos) {
      size_t b = line.find_first_not_of(' ', h + 1), e = line.find_last_not_of(" \r");
      std::string t = (b == std::string::npos || e < b) ? std::string() : line.substr(b, e - b + 1);
      tag = t == "I" ? 1 : t == "PW" ? 2 : t == "M(R)" ? 3 : t == "M(W)" ? 4 : t == "M(WI)" ? 5 : 7;
      if (tag == 7 && s_tag_other_strings.insert(t).second) printf("# WI-038: unknown trace type comment '%s' (tag 7)\n", t.c_str());
    }
    if( ((comment_pos = line.find("  #")) != std::string::npos) ||
        ((comment_pos = line.find(" #")) != std::string::npos) ||
        ((comment_pos = line.find("#")) != std::string::npos)) {
      line.resize(comment_pos);
    }
    tokenize(tokens, line, " ");

    int num_tokens = tokens.size();

    if (num_tokens != 2 & num_tokens != 3) {
      throw ConfigurationError("Trace {} format invalid! (got {} tokens in line num. {})", m_file_path_str, num_tokens, m_trace_nline);
    }
    int bubble_count = std::stoi(tokens[0]);

    Addr_t load_addr = std::stoll(tokens[1], nullptr, 0);
    load_addr += get_aslr_offset(m_asid);
    assert(addr_get_asid(load_addr) == 0); // make sure the ASID bits are 0.
    load_addr = addr_set_asid(load_addr, m_asid); // add ASID to the address

    bool has_store = num_tokens == 2 ? false : true;
    if (has_store) {
      Addr_t store_addr = std::stoll(tokens[2], nullptr, 0);
      store_addr += get_aslr_offset(m_asid);
      assert(addr_get_asid(store_addr) == 0);
      store_addr = addr_set_asid(store_addr, m_asid);  // add ASID to the address

      m_trace.push_back({bubble_count, load_addr, store_addr, tag});
    } else {
      m_trace.push_back({bubble_count, load_addr, -1, tag});
    }
  }
  return !m_trace_file->fail();
}


const SimpleO3Core::Trace::Inst& SimpleO3Core::Trace::get_next_inst() {
  // do we need to read the next instructions from file? (end of the current inst. trace and more insts in the file)
  if((m_trace_length == 0) || ((m_curr_trace_idx == (m_trace_length-1)) && (m_trace_file != nullptr))) {
    for(int i=0; i<INST_READ_BATCH; i++) { // read up to 1k instructions
      if(!read_next_inst()) {
        // just read the last instruction
        m_trace_file.reset(); // frees trace file and makes unique_ptr==nullptr
        break;
      }
    }
    m_trace_length = m_trace.size();
  }

  const Inst& inst = m_trace[m_curr_trace_idx];
  m_curr_trace_idx = (m_curr_trace_idx + 1) % m_trace_length;

  return inst;
}

SimpleO3Core::InstWindow::InstWindow(int ipc, int depth):
m_ipc(ipc), m_depth(depth),
m_ready_list(depth, false), m_addr_list(depth, -1) {};

bool SimpleO3Core::InstWindow::is_full() {
  return m_load == m_depth;
}

void SimpleO3Core::InstWindow::insert(bool ready, Addr_t addr) {
  m_ready_list.at(m_head_idx) = ready;
  m_addr_list.at(m_head_idx) = addr;

  m_head_idx = (m_head_idx + 1) % m_depth;
  m_load++;
}

int SimpleO3Core::InstWindow::retire() {
  if (m_load == 0) return 0;

  int num_retired = 0;
  while (m_load > 0 && num_retired < m_ipc) {
    if (!m_ready_list.at(m_tail_idx))
      break;

    m_tail_idx = (m_tail_idx + 1) % m_depth;
    m_load--;
    num_retired++;
  }
  return num_retired;
}

void SimpleO3Core::InstWindow::set_ready(Addr_t addr) {
  if (m_load == 0) return;

  int index = m_tail_idx;
  for (int i = 0; i < m_load; i++) {
    if (m_addr_list[index] == addr) {
      m_ready_list[index] = true;
    }
    index++;
    if (index == m_depth) {
      index = 0;
    }
  }
}

SimpleO3Core::SimpleO3Core(int id, int ipc, int depth, size_t num_expected_insts, size_t warmup_percent, std::string trace_path, bool cows_accel_zero_page, ITranslation* translation, SimpleO3LLC* llc)
  : m_id(id), m_window(ipc, depth), m_trace(trace_path, cows_accel_zero_page), m_num_expected_insts(num_expected_insts), m_warmup_percent(warmup_percent), m_num_warmup_insts(warmup_percent * num_expected_insts / 100), m_translation(translation), m_llc(llc) {
  // Fetch the instructions and addresses for tick 0
  auto inst = m_trace.get_next_inst();
  m_num_bubbles = inst.bubble_count;
  m_load_addr = inst.load_addr;
  m_writeback_addr = inst.store_addr;
  m_load_tag = inst.tag;   // WI-038

  // if no warmup, consider the warmup period finished at the beginning.
  finished_warmup = (m_num_warmup_insts == 0);
}

void SimpleO3Core::tick() {
  m_clk++;

  auto insts_retired = m_window.retire();
  s_insts_retired += insts_retired;
  s_total_insts_retired_post_warmup += insts_retired;

  {
    const size_t PRINT_EVERY_INSTS = 1000000;
    if(s_insts_retired > (s_prev_insts_retired + PRINT_EVERY_INSTS)) {
      auto insts = s_insts_retired - s_prev_insts_retired;
      auto cycle = m_clk - s_prev_clk;
      s_stats_ipc.push_back({m_clk, 1.0f*insts/cycle});
      if (CoWsCache* cc = m_llc->get_cows_cache()) {   // WI-018 amendment: sampled with the IPC samples (stats only)
        std::array<uint64_t, 3> k{0, 0, 0};
        if ((size_t)m_id < cc->m_core_fill_kind.size()) k = cc->m_core_fill_kind[m_id];
        s_stats_cows_interval.push_back({(uint64_t)m_clk, k[0], k[1], k[2]});
      }
      if (cows_pair_stats().on) {   // WI-040 (stats only): sampled with the IPC samples
        std::vector<uint64_t> r{(uint64_t)m_clk};
        for (int s : {m_id, -1}) { auto& a = cows_pair_stats().slot(s); r.insert(r.end(), a.begin(), a.end()); }
        s_stats_pair_interval.push_back(r);
      }
      if(m_id == 0) {
        printf("# Core %d: Retired %lu instructions at cycle %lu (%.2f IPC for the last %lu instructions)\n",
               m_id, (unsigned long)s_insts_retired, (unsigned long)m_clk, 1.0f*insts/cycle, (unsigned long)insts);
      }
      s_prev_insts_retired = s_insts_retired;
      s_prev_clk = m_clk;
    }
  }

  if (!reached_expected_num_insts) {
    if (s_insts_retired >= m_num_expected_insts) {
      reached_expected_num_insts = true;
      s_cycles_recorded = m_clk;
      s_cycles_recorded_post_warmup = m_clk - m_finished_warmup_at_cycle;
      s_insts_retired_post_warmup = m_num_expected_insts - m_finished_warmup_at_inst;
    }
  }

  if (!finished_warmup) {
    if (s_insts_retired >= m_num_warmup_insts) {
      printf("# Core %d finished warmup at cycle %lu after retiring %lu instructions (limit=%lu or %lu%%).\n",
             m_id, (unsigned long)m_clk, (unsigned long)s_insts_retired, m_num_warmup_insts, m_warmup_percent);

      m_finished_warmup_at_cycle = m_clk;
      m_finished_warmup_at_inst = s_insts_retired;
      finished_warmup = true;
    }
  }

  // First, issue the non-memory instructions
  int num_inserted_insts = 0;
  while (m_num_bubbles > 0) {
    //      printf("m_clk=%ld, m_num_bubbles==%d\n", (unsigned long)m_clk, m_num_bubbles);
    if (num_inserted_insts == m_window.m_ipc) {
      return;
    }
    if (m_window.is_full()) {
      return;
    };
    m_window.insert(true, -1);
    num_inserted_insts++;
    m_num_bubbles--;
  }

  // Second, try to send the load to the LLC
  if (m_load_addr != -1) {
    if (num_inserted_insts == m_window.m_ipc) {
      return;
    }
    if (m_window.is_full()) {
      return;
    };

    Request load_request(m_load_addr, Request::Type::Read, m_id, m_callback);
    load_request.trace_tag = m_load_tag;   // WI-038 (stats only)
    if (!m_translation->translate(load_request)) {
      return;
    };

    if (m_llc->send(load_request)) {
      m_window.insert(false, load_request.addr);
      m_load_addr = -1;
      if (m_writeback_addr != -1) {
        // If there is still writeback, return without getting the next trace line
        // The write back will be issued in the next cycle
        // TODO: Should we allow both load and writeback to issue at the same cycle?
        return;
      }
    } else {
      return;
    }
  }

  // Third, try to send the writeback to the LLC
  if (m_writeback_addr != -1) {
    Request writeback_request(m_writeback_addr, Request::Type::Write, m_id, m_callback);
    writeback_request.trace_tag = 6;   // WI-038 (stats only): the record's 3rd-token core write
    if (!m_translation->translate(writeback_request)) {
      return;
    };
    if (!m_llc->send(writeback_request)) {
      return;
    }
  }

  auto inst = m_trace.get_next_inst();
  m_num_bubbles = inst.bubble_count;
  m_load_addr = inst.load_addr;
  m_writeback_addr = inst.store_addr;
  m_load_tag = inst.tag;   // WI-038
}

void SimpleO3Core::receive(Request& req) {
  m_window.set_ready(req.addr);

  if (req.arrive != -1 && req.depart > m_last_mem_cycle) {
    if (!reached_expected_num_insts) {
      s_mem_access_cycles += (req.depart - std::max(m_last_mem_cycle, req.arrive));
      m_last_mem_cycle = req.depart;
    }
  }
}

void SimpleO3Core::fini() {
  s_total_cycles_recorded_post_warmup = m_clk - m_finished_warmup_at_cycle;

  printf("# fini: stats_ipc.size()=%lu\n", (unsigned long)s_stats_ipc.size());
  dump_raw_stats(s_stats_ipc,
                 fmt::format("core{}_ipc_stats", m_id),
                 fmt::format("# IPC trace: (cycle, ipc)"),
                 formatter_2tuple);
  if (!s_stats_cows_interval.empty()) {   // WI-018 amendment: one row per IPC sample, same order as core<N>_ipc_stats
    std::ofstream of(fmt::format("core{}_cows_interval", m_id));
    of << "# CoWs LLC read-miss fills of this core, cumulative from the start: cycle written redirected not_renamed" << std::endl;
    for (const auto& r : s_stats_cows_interval) of << r[0] << "\t" << r[1] << "\t" << r[2] << "\t" << r[3] << std::endl;
  }
  if (!s_stats_pair_interval.empty()) {   // WI-040
    std::ofstream of(fmt::format("core{}_pair_interval", m_id));
    of << "# WI-040 cumulative from cycle 0: cycle, then for this core and for the global slot (source -1): all_hit all_conf all_miss cows_hit cows_conf"
          " cows_miss cows_act pair_act pair_act_conf" << std::endl;
    for (const auto& r : s_stats_pair_interval) { for (size_t i = 0; i < r.size(); i++) of << (i ? "\t" : "") << r[i]; of << std::endl; }
  }
}

}        // namespace Ramulator
