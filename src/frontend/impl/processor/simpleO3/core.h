#ifndef     RAMULATOR_FRONTEND_PROCESSOR_CORE_H
#define     RAMULATOR_FRONTEND_PROCESSOR_CORE_H

#include <vector>
#include <set>
#include <string>
#include <functional>
#include <random>

#include "base/type.h"
#include "base/request.h"
#include "base/popen_istream.h"
#include "translation/translation.h"

namespace Ramulator {

class SimpleO3LLC;

class SimpleO3Core : public Clocked<SimpleO3Core> {
  friend class SimpleO3;
  class Trace {

    friend class SimpleO3Core;
    struct Inst {
      int bubble_count = 0;
      Addr_t load_addr = -1;
      Addr_t store_addr = -1;
      uint8_t tag = 0;   // WI-038 (stats only): record type comment, 0 none, 1 I, 2 PW, 3 M(R), 4 M(W), 5 M(WI), 7 other

      std::string toString() const {
        return "Bubbles: " + std::to_string(bubble_count) +
               ", Load Addr: " + std::to_string(load_addr) +
               ", Store Addr: " + std::to_string(store_addr);
      }
    };

    std::vector<Inst> m_trace;
    size_t m_trace_nline = 0;
    std::set<std::string> s_tag_other_strings;   // WI-038 (stats only): distinct unknown type comments (expected none)
    size_t m_trace_length = 0;
    size_t m_curr_trace_idx = 0;

    // input trace stream
    std::string m_file_path_str;
    int64_t m_asid = 0;
    std::unique_ptr<PopenIstream> m_trace_file;
    bool m_cows_accel_zero_page;

    static const size_t INST_READ_BATCH = 100000;

    public:
      Trace(std::string file_path_str, bool cows_accel_zero_page);
      const Inst& get_next_inst();
      bool read_next_inst();

      // singleton for a global ASLR DB
      static uint32_t dram_page_bytes;
      static uint64_t get_aslr_offset(uint64_t asid)
      {
        static std::unordered_map<uint64_t, uint64_t> asid_db;
        static std::mt19937 gen(1234);
        static std::uniform_int_distribution<> distrib(1, 1000);

        if(auto it = asid_db.find(asid); it != asid_db.end()) {
          return it->second;
        }

        // generate new offset
        uint64_t page_count = distrib(gen);
        uint64_t offset = dram_page_bytes * page_count;
        asid_db[asid]=offset;

        return offset;
      }
  };

  /**
   * @brief   Simplified ROB of an O3 processor.
   * @details
   * We model
   */
  class InstWindow {
    friend class SimpleO3Core;
    private:
      int m_ipc = 4;          // How many instructions we can retire in a cycle
      int m_depth = 128;      // How many inflight instructions we can keep track of

      int m_load = 0;         // The current load
      int m_head_idx = 0;     // Head index. New instructions are inserted at the head index.
      int m_tail_idx = 0;     // Tail index. The instruction at the tail will be retired first.

      std::vector<bool>   m_ready_list;   // Bitvector to mark whether each instruction is ready to be retired.
      std::vector<Addr_t> m_addr_list;    // Which address is each LD/ST instruction targeting? TODO: Perf. optimization with unordered map?

    public:
      InstWindow(int ipc = 4, int depth = 128);


      bool   is_full();

      /**
       * @brief   Inserts an instruction to the window.
       *
       * @param ready True if instruction is a non-memory instruction. False otherwise.
       * @param addr  -1 if non-memory, the actual LD/ST address otherwise.
       */
      void   insert(bool ready, Addr_t addr);

      /**
       * @brief   Tries to retire instructions from the tail of the window
       *
       * @return int The number of instructions retired.
       */
      int    retire();

      /**
       * @brief   Set a memory instruction to ready. Called by the callback when a request is served by the memory
       *
       */
      void   set_ready(Addr_t addr);
  };

  private:
    int m_id = -1;

    Trace m_trace;
    InstWindow m_window;
    ITranslation* m_translation;
    SimpleO3LLC* m_llc;

    std::function<void(Request&)> m_callback;

    int    m_num_bubbles = 0;
    Addr_t m_load_addr = -1;
    Addr_t m_writeback_addr = -1;
    uint8_t m_load_tag = 0;   // WI-038 (stats only): tag of the current record's load

    size_t m_num_expected_insts = 0;
    size_t m_warmup_percent = 0;
    size_t m_num_warmup_insts = 0;
    size_t m_finished_warmup_at_inst = 0;

    Clk_t m_finished_warmup_at_cycle = 0;
    Clk_t m_last_mem_cycle = 0; // The last cycle that a memory request departs from mc

  /************************************************
   *              Core Statistics
   ***********************************************/
  public:
    bool reached_expected_num_insts = false;
    bool finished_warmup = false;
    size_t s_insts_retired = 0;
    size_t s_insts_retired_post_warmup = 0;
    size_t s_total_insts_retired_post_warmup = 0;
    size_t s_cycles_recorded = 0;
    size_t s_cycles_recorded_post_warmup = 0;
    size_t s_total_cycles_recorded_post_warmup = 0;
    Clk_t  s_mem_access_cycles = 0;

    std::vector<std::tuple<Clk_t, float>> s_stats_ipc;
    std::vector<std::array<uint64_t, 4>> s_stats_cows_interval;   // WI-018: (cycle, written, redirected, not renamed) cumulative fills
    std::vector<std::vector<uint64_t>> s_stats_pair_interval;   // WI-040: (cycle, this core's slot..., global slot...) cumulative
    size_t s_last_printed_insts = 0;
    size_t s_prev_insts_retired = 0;
    size_t s_prev_clk = 0;

  public:
    SimpleO3Core(int id, int ipc, int depth, size_t num_expected_insts, size_t warmup_percent, std::string trace_path, bool cows_accel_zero_page, ITranslation* translation, SimpleO3LLC* llc);

    /**
     * @brief   Ticks the core.
     *
     */
    void tick() override;

    /**
     * @brief   Called when a request is served by the memory.
     *
     */
    void receive(Request& req);

    void fini();
  };

}        // namespace Ramulator


#endif   // RAMULATOR_FRONTEND_PROCESSOR_CORE_H
