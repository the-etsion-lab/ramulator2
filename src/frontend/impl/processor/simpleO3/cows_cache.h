#pragma once

#define VICTIM_ADDRESS 0x206840100

#include <vector>
#include <array>
#include <list>
#include <deque>
#include <algorithm>
#include <map>
#include <bit>
#include <cassert>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "base/type.h"
#include "base/request.h"
#include <memory>
#include <limits>
#include <map>
#include "base/debug.h"

namespace Ramulator {

class IMemorySystem;   // WI-019

template<class T>
static bool is_power_of_2(T val) {
    return (val & (val-1)) == 0;
}

class CoWsCache {

public:
    struct CoWsStats {
        std::string stats_fname;
    };

    class AddrParser {
        public:
        static uint64_t s_dram_page_bytes;
        static uint64_t s_bytes_per_line;
        static uint32_t s_nsets;

        static inline uint32_t getNumBlocksPerPage() {
            return (uint32_t)(s_dram_page_bytes / s_bytes_per_line);
        }
        static inline uint64_t getDramPageBits() { // number of bits for offset within a dram page
            return std::countr_zero(s_dram_page_bytes);
        }
        static inline Addr_t getDramPageOffsetMask() { // mask to get offset inside a dram page address from memory address
            return ((((Addr_t)1)<<getDramPageBits()) - 1);
        }
        static inline Addr_t getDramPageAddrMask() { // mask to get dram page address from memory address
            return ~getDramPageOffsetMask();
        }
        static inline uint32_t getNumSets() {
            return s_nsets;
        }
        static inline uint64_t getSetBits() { // number of bits for offset within a dram page
            return std::countr_zero(getNumSets());
        }
        static inline Addr_t getSetMask() { // number of bits for offset within a dram page
            return (((Addr_t)1<<getSetBits()) - 1);
        }
        static inline uint32_t getBlockIdx(Addr_t baddr) {
            return (uint32_t)((baddr & getDramPageOffsetMask()) / s_bytes_per_line);
        }

        public:
        AddrParser() = delete;
        AddrParser(Addr_t addr) : m_addr(addr) {}

        inline Addr_t getPageAddr() const {
            return m_addr & getDramPageAddrMask();
        }
        inline Addr_t getPageNum() const {
            return m_addr >> getDramPageBits();
        }
        inline uint32_t getSetID() const {
            return (uint32_t)(getPageNum() & getSetMask());
        }
        inline Addr_t getTag() const {
            return (getPageNum() >> getSetBits());
        }

        std::string toString() const;

        private:
        const Addr_t m_addr;
    };

    class Line;
    // WI-019: one in-flight table-line READ (cows_table_access: real). All entries that need that 64B table line wait on it: the demand
    // entry, its line-fetch siblings, later misses/half-misses on them, the C1 evict update and the LLC requests that depend on them.
    struct TableToken {
        bool done = false;
        Clk_t done_clk = 0;
        Clk_t created_clk = 0;      // end-to-end latency = done_clk - created_clk (incl. back-pressure wait before the controller)
        std::vector<Line*> lines;   // CoWs entries made ready at completion (only if their tok is still this token)
        uint32_t waiters = 0;       // LLC requests (fills / writebacks) that waited on it
        std::vector<std::shared_ptr<TableToken>> parts;     // WI-020: a combined token (E=8: 2 table lines) is done when all parts are
        std::vector<std::weak_ptr<TableToken>> parents;     // WI-020: combined tokens waiting on this one
    };
    using TokenPtr = std::shared_ptr<TableToken>;
    static constexpr Clk_t NOT_READY = std::numeric_limits<Clk_t>::max() / 4;   // whenReady of an entry whose table read is in flight

    class Line {
        public:
        static const uint32_t PHYS_ADDRESS_SPACE_BITS = 52; // ARMv8.2 supports a 52b physical address space
        TokenPtr tok;   // WI-019: the table read this entry waits on (real mode); null in fixed mode
        Addr_t pageAddr() const { return page_phys_addr; }   // WI-019
        uint32_t touched_mask = 0;   // WI-020 (region entries): covered pages looked up while this entry is resident (review Z5)
        static uint64_t bytes_per_line;

        static inline uint32_t getDataBitSize() {
            return AddrParser::getNumBlocksPerPage();
        }
        static inline uint32_t getTagBits() {
            return (PHYS_ADDRESS_SPACE_BITS - CoWsCache::AddrParser::getDramPageBits() - CoWsCache::AddrParser::getSetBits()) + 2; // dirty + valid bits
        }

        private:
            bool valid;
            bool dirty;


            Addr_t page_phys_addr;
            Addr_t tag;
            uint32_t set_id;

            bool ready = false; // whether this line is ready (i.e., is still inflight?)
            bool pending; // in the pending list
            Clk_t ready_clk = -1;

            std::vector<bool> block_map;
            uint32_t max_present_count;

            const Addr_t NULL_ADDR = (Addr_t)-1;

        public:
            Line() : block_map(CoWsCache::AddrParser::getNumBlocksPerPage()) { reset(); }
            uint64_t touch_order = 0;   // WI-013: order in which the page was first touched (source pool index = order mod pool)
            bool prefetched = false;    // WI-015: installed as a table-line sibling, not yet used or evicted
            bool prefetched_on_evict = false;   // WI-015 T5: the sibling came with a table read of the dirty-evict path
            int64_t bank_touch_order = -1;   // WI-013 same_bank: first-touch order within the page's own bank (-1: not yet assigned)

            void reset() {
                valid = false;
                dirty = false;


                setPageAddr(NULL_ADDR);
                tag = NULL_ADDR;
                set_id=(uint32_t)-1;

                ready = false;
                pending = false;
                ready_clk = -1;
                std::fill(block_map.begin(), block_map.end(), false);
                max_present_count = 0;
            }

            Addr_t getTag() const {
                assert(page_phys_addr!=NULL_ADDR);
                return tag;
            }

            Addr_t getSetID() const {
                assert(page_phys_addr!=NULL_ADDR);
                return set_id;
            }

            void setPageAddr(Addr_t page_addr) {
                page_phys_addr = page_addr;
                AddrParser ap(page_addr);
                tag =ap.getTag();
                set_id = ap.getSetID();

                // verify address parser
                if(page_addr!=NULL_ADDR && (tag << (CoWsCache::AddrParser::getDramPageBits() + CoWsCache::AddrParser::getSetBits()) | set_id << CoWsCache::AddrParser::getDramPageBits()) != page_addr) {
                    std::cerr<<"Error: address/tag/set mismatch:"<<std::endl;
                    std::cerr<<ap.toString();
                    assert(0);
                }
            }

            void setWhenReady(Clk_t when_ready) {
                ready_clk = when_ready;
                ready = false;
            }

            bool checkIfReady(Clk_t now) {
                if(now >= ready_clk) {   // WI-004 C2: ready at ready_clk (consistent with lookups)
                    ready = true;
                    pending = false;
                }
                return ready;
            }

            Clk_t getWhenReady() const {
                return ready_clk;
            }

            bool isReady() const {
                return ready;
            }

            void setPending(bool p) {
                pending = p;
            }

            bool getPending() const {
                return pending;
            }

            void setValid(bool v) {
                valid = v;
            }

            bool isValid() const {
                return valid;
            }

            void setDirty(bool d) {
                dirty = d;
            }

            bool isDirty() const {
                return dirty;
            }

            bool getBlockID(uint32_t block_id) const {
                assert(block_id < block_map.size());
                return block_map[block_id];
            }

            void setBlockID(uint32_t block_id, bool present) {
                DBG("block=%u, block_map.size()=%d", block_id, (int)block_map.size());

                assert(block_id < block_map.size());
                if(block_map[block_id] != present) {
                    if(present) max_present_count++;
                }
                block_map[block_id] = present;
            }

            uint32_t getNumBlocks() {
                return (uint32_t)std::count_if(block_map.begin(), block_map.end(), [](bool b) { return b == true; });
            }

            std::string toString() const;
        };

public:
    // replacement policies
    using CacheSet_t = std::list<Line*>;   // LRU queue for the set. The head of the list is the least-recently-used way.

    // The head of the list is the least-recently-used way (aka victim).
    class ReplPolicy {
        public:
        CoWsCache* m_cows_cache = nullptr;

        virtual ~ReplPolicy() {}

        void setCowsCache(CoWsCache* cows_cache) {
            assert(m_cows_cache == nullptr);
            m_cows_cache = cows_cache;
        }

        virtual std::string name() const = 0;
        // all methods return:
        // bool 1: hit/miss in the cows_cache
        // bool 2: was a block evicted from the cows_cache
        // bool 3: unhandled_miss: whether the miss was handled (e.g., if all lines in the set are pending, the miss cannot be handled and should be retried later)
        virtual std::tuple<bool,bool,bool> llc_hit(CacheSet_t& set, Line* page, uint32_t block_id, bool is_write, Line* bits = nullptr) const = 0;
        virtual std::tuple<bool,bool,bool> llc_miss(CacheSet_t& set, Line* page, uint32_t block_id, bool is_write, Line* bits = nullptr) const = 0;
        virtual std::tuple<bool,bool,bool> llc_evict(CacheSet_t& set, Line* page, uint32_t block_id, bool is_write, Line* bits = nullptr) const = 0;

        protected:
        virtual CacheSet_t::iterator victim(CacheSet_t& set) const {
            for(auto it = set.begin(); it != set.end(); ++it) {
                if((*it)->isReady()) {
                    return it;
                }
            }

            return set.end();
        }

        CacheSet_t::iterator find_in_set(CacheSet_t& set, Addr_t tag) const {
            auto match = [tag](Line* l){ return (l->getTag() == tag);};
            return std::find_if(set.begin(), set.end(), match);
        }

        std::tuple<CacheSet_t::iterator, bool> alloc_line(CacheSet_t& set, Line* page) const {
            CacheSet_t::iterator it;
            bool do_evict = false;

            // set not full? add a new line
            if(set.size() < m_cows_cache->m_assoc) {
                set.push_back(page);
                it = std::prev(set.end());
            }
            else {
                do_evict = true;

                // set is full so get the a victim
                it = victim(set);

                // no victim? return
                if(it == set.end()) {
                    return {set.end(), do_evict};
                }

                auto victim = *it;
                set.erase(it);
                set.push_back(page);
                if (m_cows_cache->m_entry_pages > 1) m_cows_cache->evict_region(victim);   // WI-020: region dirty = OR of its pages (Z1/Z2)
                if(victim->prefetched) {   // WI-015: a table-line sibling evicted before any use
                    victim->prefetched = false;
                    m_cows_cache->s_prefetch_evicted_unused++;
                }

                // WI-004 D3: a dirty victim entry is written back to the CoWs table. Counted only: table writes are
                // off the critical path and have no DRAM traffic in this model (D-05).
                if(victim->isDirty()) {
                    victim->setDirty(false);
                    m_cows_cache->s_table_writes++;
                    if (m_cows_cache->m_real_table)   // WI-019: a real masked WRITE of the victim's table line
                        m_cows_cache->table_write(victim->pageAddr() >> AddrParser::getDramPageBits());
                }

                m_cows_cache->s_evicts++;
            }

            return { it, do_evict };
        }

        void move_to_mru(CacheSet_t& set, CacheSet_t::iterator it) const {
            // move the accessed line to MRU (tail of list)
            auto line = *it;
            set.erase(it);
            set.push_back(line);
        }

        public:
        // WI-015 (ported from diag/q05-sectored dd6eebe): install an entry fetched with another entry's table line;
        // false if already present or no ready victim (in-flight entries are never evicted)
        // returns 0 installed, 1 already present, 2 dropped (no ready victim)
        int install(CacheSet_t& set, Line* page) const {
            if(find_in_set(set, page->getTag()) != set.end()) return 1;
            auto [it, ev] = alloc_line(set, page);
            return it != set.end() ? 0 : 2;
        }
        static void dump_set(const CacheSet_t& set, Addr_t page_addr, const std::string &s) {
            printf("%s[dump_set]: page_addr=0x%lx, set.size=%zu\n", s.c_str(), (unsigned long)page_addr, set.size());
            for (auto line : set) {
                Addr_t tag = line->getTag();
                if (tag == page_addr)
                    printf("  * tag=0x%lx  <-- match\n", (unsigned long)tag);
                else
                    printf("    tag=0x%lx\n", (unsigned long)tag);
            }
        }

    };

    // The head of the list is the least-recently-used way.
    class LRU_nohit : public ReplPolicy  {
        public:
        virtual std::string name() const override { return "LRU_nohit"; }
        std::tuple<bool,bool,bool> llc_hit(CacheSet_t& set, Line* page, uint32_t block_id, bool is_write, Line* bits = nullptr) const override;
        std::tuple<bool,bool,bool> llc_miss(CacheSet_t& set, Line* page, uint32_t block_id, bool is_write, Line* bits = nullptr) const override;
        std::tuple<bool,bool,bool> llc_evict(CacheSet_t& set, Line* page, uint32_t block_id, bool is_write, Line* bits = nullptr) const override;
    };

private:
    const uint32_t m_nlines;
    const uint32_t m_nsets;
    const uint32_t m_assoc;
    const uint32_t m_cache_line_bytes;
    const uint32_t m_dram_page_bytes;

    const CoWsStats m_stats;

    const uint32_t m_dram_latency_on_translation;
    const uint32_t m_access_latency;

    const uint32_t m_dram_page_bit_offset;
    const Addr_t m_dram_page_mask;

    const bool m_always_miss;

    // perfect cache
    std::unordered_map<Addr_t, Line> m_perfect_cache;

    // list of pending hit-under-miss lines
    std::list<Line*> m_pending_lines;

    std::vector<CacheSet_t> m_cache_sets;
    ReplPolicy* m_policy;

    // track the number of valid lines in llc
    uint32_t m_lines_in_llc;
    std::vector<std::pair<uint32_t, uint32_t>> m_stats_cows2llc_valid;
    std::vector<Clk_t> m_stats_cows_miss_clk;
    std::vector<uint64_t> m_stats_set_access;
    std::vector<uint64_t> m_stats_set_miss;

public:
    // public stats
    uint64_t s_hits = 0;
    uint64_t s_misses = 0;
    uint64_t s_half_misses = 0; // hit-under-miss
    uint64_t s_miss_not_handled = 0; // hit-under-miss
    uint64_t s_access = 0;
    uint64_t s_evicts = 0;

    uint64_t s_accesses_on_llc_hit = 0;
    uint64_t s_accesses_on_llc_miss = 0;
    uint64_t s_accesses_on_llc_evict = 0;
    uint64_t s_misses_on_llc_hit = 0;
    uint64_t s_misses_on_llc_miss = 0;
    uint64_t s_misses_on_llc_evict = 0;
    uint64_t s_half_misses_on_llc_hit = 0;
    uint64_t s_half_misses_on_llc_miss = 0;
    uint64_t s_half_misses_on_llc_evict = 0;
    uint64_t s_miss_not_handled_on_llc_hit = 0;
    uint64_t s_miss_not_handled_on_llc_miss = 0;
    uint64_t s_miss_not_handled_on_llc_evict = 0;
    uint64_t s_lookups_write_alloc = 0;   // WI-004 D2: LLC-miss lookups for write-allocate fills (bit NOT set there)
    uint64_t s_bits_set = 0;              // WI-004 D2: written-block bits set (dirty LLC writebacks to a block not yet set)
    uint64_t s_table_writes = 0;          // WI-004 D3: dirty CoWs entries written back to the table (evictions + C1 updates)
    uint64_t s_table_reads = 0;           // WI-004 D3: entries fetched from the table (real misses on all paths + C1 fetches)

    // WI-004 D9: entry = tag (incl. valid+dirty) + source-page index + source-valid bit + written-block bitmap.
    // The source page is a row in the same bank (D-08 C1), so the index is log2(rows per bank).
    uint64_t s_src_index_bits = 0;
    uint64_t s_entry_bits = 0;
    uint64_t s_cache_bytes = 0;
    void set_source_index_bits(uint32_t src_index_bits);

    // WI-013: source-row redirect of reads of unwritten blocks (every page with an entry is treated as renamed)
    enum class Placement { SELF, RANDOM, SAME_BANK };
    Placement m_placement = Placement::SELF;
    uint64_t m_source_pool = 0;        // number of distinct source rows
    double m_renamed_fraction = 1.0;   // fraction of tracked pages that are renamed (seeded hash of the page); 1.0 = all (worst case)
    uint64_t s_not_renamed_unwritten_misses = 0;   // unwritten-block misses of pages that are not renamed (read at the own row)
    uint64_t m_total_rows = 0;         // all rows of the memory (channel x rank x bg x bank x row)
    uint64_t m_rows_per_bank = 0;
    uint32_t m_row_shift = 0;          // address bit of the row field (same_bank)
    uint64_t s_redirected_reads = 0;      // all redirected DRAM reads (loads + write-allocate fills)
    uint64_t s_redirected_fills = 0;      // of which write-allocate fills (PI ruling: fills of unwritten blocks are redirected)
    uint64_t s_unwritten_block_misses = 0;
    uint64_t s_written_block_misses = 0;
    // WI-018 amendment (stats only): per-core cumulative LLC read-miss fills by kind, [core][0 written, 1 redirected (unwritten,
    // renamed), 2 not renamed (unwritten)]; sampled by each core at its 1M-instruction IPC samples (core<N>_cows_interval)
    std::vector<std::array<uint64_t, 3>> m_core_fill_kind;
    // WI-033 (Q-23, stats only; nothing feeds back into timing): spatial locality of CoWs-cache misses.
    //  - 5 shadow CoWs caches (same sets / ways, LRU on access like LRU_nohit's miss / evict paths); a shadow MISS fetches the window's
    //    absent neighbours (MRU) then the entry (MRU); a shadow hit fetches nothing. avoided = shadow hit & real miss, extra = shadow
    //    miss & real hit (real hit = the entry is in the real cache, incl. hit-under-miss).
    //  - distance |g - g_prev| between consecutive table reads of a stream (stream = source core on llc_miss, one write-back stream);
    //  - time from a table read of g to the next table read of g' with 1 <= |g' - g| <= 2 (any stream).
    bool m_loc_stats = false;
    uint8_t m_loc_tag = 0;   // WI-038 (stats only): request trace_tag, set by the LLC with m_loc_core; written to the lookup record's byte 15 (kind 0)
    int m_loc_core = -1;   // set by the LLC before llc_miss (source core) / llc_evict (-1 = write-back stream)
    static constexpr int kLocWindows = 5;   // +1, +-1, +-2, aligned 4, aligned 8
    struct LocShadow { std::vector<std::deque<uint64_t>> sets; uint64_t avoided = 0, extra = 0; };
    std::array<LocShadow, kLocWindows> m_loc_shadow;
    uint64_t s_loc_real_misses = 0, s_loc_real_hits = 0;
    std::array<uint64_t, kLocWindows> s_loc_avoided{}, s_loc_extra{};
    std::map<int, uint64_t> m_loc_prev;                 // stream -> previous table-read entry
    std::array<uint64_t, 7> s_loc_dist{};               // 0, 1, 2, 3-4, 5-16, 17-256, > 256
    std::unordered_map<uint64_t, std::vector<Clk_t>> m_loc_pending;   // entry -> clocks of table reads waiting for a +-2 neighbour
    std::array<uint64_t, 5> s_loc_ttn{};                // < 100, 100-300, 300-1000, > 1000, never (set at finalize)
    // WI-033 B1 (stats only, cows_miss_locality_b1): pollution-free variants.
    //  LRU insertion (+1, +-2, al4): neighbours enter at the LRU end, the demand entry at MRU.
    //  Side buffer (+-2, al8 x N = 64 / 256 / 1024): the main cache is the real cache; neighbours of a table read that are in neither the
    //  real cache nor the buffer are pushed into a FIFO of N entry ids; a real miss found in the buffer is avoided (no read, no fetch).
    //  At each push, buffer entries already in the real cache are dropped first (review B-N1). Evict-path avoided reported apart (B-N2).
    bool m_loc_b1 = false;
    static constexpr int kLruWindows = 3, kBufCfgs = 6;
    std::array<LocShadow, kLruWindows> m_loc_lru;
    std::array<uint64_t, kLruWindows> s_lru_avoided{}, s_lru_extra{};
    struct LocBuf { std::deque<uint64_t> q; std::unordered_set<uint64_t> in; size_t cap = 0; int win = 0; };
    std::array<LocBuf, kBufCfgs> m_loc_buf;
    std::array<uint64_t, kBufCfgs> s_buf_avoided{}, s_buf_avoided_evict{};
    bool loc_real_present(uint64_t g);
    void loc_b1(uint64_t g, bool real_present);
    void loc_access(Addr_t page_num, bool real_present, Clk_t clk);
    // WI-035 Part A (stats only): binary lookup trace (cows_lookup_trace). Header (A-N4) then 16-byte records:
    // u64 cycle | u32 physical page | i8 core (-1 write-back path) | u8 kind (0 llc_miss, 1 llc_evict, 2 WARMUP_END) | u8 outcome
    // (0 hit, 1 miss, 2 hit-under-miss, 3 not handled) | u8 tag (v2, WI-038: request trace_tag for kind 0, else 0; v1: pad 0). Recorded from the start; the marker at the warmup reset.
    FILE* m_trace = nullptr;
    std::vector<uint8_t> m_trace_buf;
    void trace_open(const std::string& path);
    void trace_rec(Clk_t clk, Addr_t page_num, int core, uint8_t kind, uint8_t outcome);
    void trace_close();
    void loc_finalize();
    uint64_t s_tracked_pages = 0;         // pages with an entry (= renamed pages when placement != self); whole run
    // WI-015: table-line fetch - one table read brings the whole 64B table line (entries_per_line entries of consecutive pages)
    bool m_table_line_fetch = false;
    uint32_t m_entries_per_line = 4;      // cows_table_entries_per_line (PI ruling T1: tagless 83-b table entries, 4 per 64B line)
    uint64_t s_line_fetches = 0;          // real table reads with line fetch on
    uint64_t s_line_siblings_installed = 0;
    uint64_t s_line_siblings_present = 0; // T3: sibling already in the CoWs cache
    uint64_t s_line_siblings_dropped = 0; // T3: no ready victim in the sibling's set
    uint64_t s_line_sibling_victim_writes = 0;   // T2: dirty entries evicted by sibling installs (table writes)
    uint64_t s_prefetch_useful = 0;       // a sibling's first later lookup was a hit or half-miss (a table read avoided)
    uint64_t s_prefetch_useful_evictpath = 0;    // T5: of which the sibling was fetched by an evict-path table read
    uint64_t s_prefetch_evicted_unused = 0;
    void fetch_line_siblings(Addr_t page_num, Clk_t ready_clk, bool on_evict);
    uint64_t s_distinct_source_rows = 0;  // distinct source rows read so far; whole run
    uint64_t m_next_touch = 0;
    std::unordered_set<uint64_t> m_used_source_rows;
    std::unordered_map<uint64_t, uint64_t> m_bank_touch;   // same_bank: next first-touch index per bank
    // called for every request the LLC sends to memory for a miss; may rewrite req.addr (original kept in orig_addr)
    void maybe_redirect(Request& req, bool is_fill);
    // WI-040 (stats only, default off): tag CoWs data requests with their page pair's rows (own row <-> same_bank source row)
    bool m_pair_stats = false;
    bool renamed_pure(const AddrParser& ap) const;                 // the renamed-fraction test of maybe_redirect, no side effects
    Addr_t source_page_pure(const Line& pl, const AddrParser& ap) const;   // same_bank source page, no side effects; -1 if never assigned
    void tag_pair(Request& req);                                   // LLC write-backs (own row; pair = source row)
    // bijection on [0, 2^bits): odd multiplies and xorshifts modulo 2^bits (no two pool indices share a row)
    static uint64_t permute(uint64_t x, uint32_t bits) {
        const uint64_t m = (bits >= 64) ? ~0ull : ((1ull << bits) - 1);
        x &= m;
        x = (x * 0x9E3779B97F4A7C15ull + 0x632BE59BD9B4E019ull) & m; x ^= x >> (bits / 2 + 1);
        x = (x * 0xBF58476D1CE4E5B9ull) & m;                          x ^= x >> (bits / 3 + 1);
        x = (x * 0x94D049BB133111EBull) & m;                          x ^= x >> (bits / 2 + 1);
        return x;
    }
    static uint64_t mix64(uint64_t x) {   // splitmix64 finalizer
        x += 0x9E3779B97F4A7C15ull; x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull; x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
        return x ^ (x >> 31);
    }
    uint32_t get_num_sets() const { return m_nsets; }       // WI-010
    uint32_t get_assoc() const { return m_assoc; }          // WI-010

    uint64_t s_cows_cycles = 0;
    uint64_t s_cows_cycles_self = 0;

public:
    CoWsCache(uint32_t nlines,
              uint32_t assoc,
              uint32_t cache_line_bytes,
              uint32_t dram_page_bytes,
              bool always_miss,
              uint32_t access_latency,
              uint32_t dram_latency_on_translation,
              CoWsCache::ReplPolicy* policy,
              const CoWsStats& stats);

    virtual ~CoWsCache() {}

    // called when simulation finished to dump stats
    void fini();

    std::tuple<bool, Line*> perfect_cache_lookup(Addr_t page_addr);

    // these functions return:
    // bool: true if hit, false if miss in the cows_cache
    // uint32_t: the latency incurred by the cows cach access (fill + potential WB)
    // bool: unhandled_miss: whether the miss was handled (e.g., if all lines in the set are pending, the miss cannot be handled and should be retried later)
    std::tuple<bool, uint32_t, bool> llc_hit(Addr_t baddr, bool is_write, Clk_t clk, int total_llc_misses);
    std::tuple<bool, uint32_t, bool> llc_miss(Addr_t baddr, bool is_write, Clk_t clk, int total_llc_misses);
    std::tuple<bool, uint32_t, bool> llc_evict(Addr_t baddr, bool evict_dirty, Clk_t clk, int total_llc_misses);

    uint32_t get_dram_latency_on_translation(Addr_t addr) {
        return m_dram_latency_on_translation;
    }
    uint32_t get_access_latency() { return m_access_latency; }

    void check_pending_lines(Clk_t clk);

    // WI-019: table reads and writes as real DRAM requests (cows_table_access: real). All of it is inert in fixed mode.
    bool m_real_table = false;
    int m_table_region = -1;        // R: the table occupies physical address bits 31-38 == R (2GB = 1024 rows in every bank)
    Clk_t m_now = 0;                // LLC clock of the last tick (completion time of table reads)
    TokenPtr m_last_token;          // set by llc_miss / llc_evict for the LLC request they returned (take_last_token)
    std::unordered_map<Addr_t, TokenPtr> m_pending_table;   // table line address -> in-flight read
    std::list<Request> m_table_queue;                        // table requests not yet accepted by the memory system
    // WI-034 (B16): cows_table_issue_delay d > 0 queues the table READs of the llc_miss path (demand and region reads) d cycles after the
    // lookup (the LLC miss is known only after the tag check). Tokens are still created at the lookup (joins / e2e unchanged). Write-back
    // path reads and table writes are not delayed (review D1). d = 0: the original path.
    uint32_t m_table_issue_delay = 0;
    bool m_in_llc_miss = false;
    struct DelayedRead { Clk_t lookup, release; Request r; };
    std::list<DelayedRead> m_table_delayed;
    uint64_t s_table_read_delayed = 0, s_table_delay_violations = 0, s_lookup_to_send_sum = 0, s_lookup_to_send_n = 0;
    float s_lookup_to_send_mean = 0;
    uint64_t s_table_tokens = 0, s_table_token_joins = 0, s_table_read_retries = 0, s_table_write_retries = 0;
    uint64_t s_table_writes_issued = 0, s_src_rows_moved = 0, s_data_in_table_region = 0;
    std::map<uint32_t, uint64_t> m_token_waiters_hist;      // LLC waiters per completed token (review R6)
    uint64_t s_table_reads_done = 0, s_table_read_e2e_sum = 0, s_token_waiters_sum = 0;
    float s_table_read_e2e_mean = 0, s_token_waiters_mean = 0;
    static constexpr Addr_t PHYS_MASK = (((Addr_t)1) << 39) - 1;   // the 39-bit DRAM physical space (RoBaRaChCo ignores higher bits)
    bool m_table_interleaved = false;   // cows_table_layout: flat (false) | interleaved (true)
    // Table line i = ppn >> 2 (4 consecutive pages, WI-015) of the 2GB table in region R (16B entry per 4KB frame, 4 per 64B line):
    //  flat:        addr = R<<31 | 64*i, through the normal mapper (a contiguous OS-reserved region; a table row = 64 lines = 256 pages)
    //  interleaved: ch = i&7, j = i>>3, addr = R<<31 | (j>>6)<<15 | (i&7)<<12 | (j&63)<<6 (consecutive lines rotate over the channels;
    //               rows advance through rank/bankgroup/bank). Same region, same 1024 rows per bank; a pure index permutation.
    Addr_t table_line_addr(Addr_t page_num) const {
        Addr_t i = (((page_num << 12) & PHYS_MASK) >> 12) >> 2;
        Addr_t base = (Addr_t)m_table_region << 31;
        if (!m_table_interleaved) return base | (i << 6);
        Addr_t j = i >> 3;
        return base | ((j >> 6) << 15) | ((i & 7) << 12) | ((j & 63) << 6);
    }
    bool in_table_region(Addr_t addr) const { return m_real_table && (int)((addr & PHYS_MASK) >> 31) == m_table_region; }
    TokenPtr table_read(Addr_t page_num, bool demand);
    void table_attach(Line* line, const TokenPtr& t);
    void table_write(Addr_t page_num);
    void issue_table_requests(IMemorySystem* ms);
    TokenPtr take_last_token() { TokenPtr t = std::move(m_last_token); m_last_token.reset(); return t; }
    void count_data_addr(Addr_t addr) { if (in_table_region(addr)) s_data_in_table_region++; }

    // WI-020: entries covering cows_entry_pages (E = 1, 4, 8) consecutive aligned pages. Region g = page >> log2(E) gives the set and
    // tag; the entry is a separate Line per region (no Lines for untouched covered pages, review Z3); per-page state (bitmap, dirty,
    // source) stays in each page's own Line. E = 1 uses the page Line itself (today's code path).
    uint32_t m_entry_pages = 1, m_entry_shift = 0;
    std::unordered_map<Addr_t, Line> m_region_lines;
    uint64_t s_region_evictions = 0, s_region_touched_sum = 0, s_region_dirty_line_writes = 0;
    uint64_t s_region_touched_hist[9] = {0};   // covered pages touched while resident, at eviction (index = popcount, E <= 8)
    Line* region_line(Addr_t page_num);
    void evict_region(Line* victim);
    TokenPtr region_table_read(Addr_t page_num);   // E <= 4: the one table line; E = 8: a combined token over 2 lines
private:
    void track_misses(Clk_t clk, int total_llc_misses) {
        static Clk_t last_print = 0;
        static uint64_t last_cows_miss_count = 0;
        static uint64_t last_llc_miss_count = 0;

#if 0
        if(clk - last_print >= 10000000) {
            Clk_t delta_clk = clk - last_print;
            uint64_t cows_delta_miss = s_misses - last_cows_miss_count;
            uint64_t llc_delta_miss = total_llc_misses - last_llc_miss_count;
            double misses_per_cycle = (double)cows_delta_miss / (double)delta_clk;
            double misses_per_llc_miss = (double)cows_delta_miss / (double)llc_delta_miss;

            printf("# COWs stats at %lu: misses/cycle %12.6lf, misses/llc %12.6lf "
                "(last_cows_miss_count=%lu, cows_delta_miss=%lu, last_llc_miss=%lu, llc_delta_miss=%lu)\n",
                    (uint64_t)clk, misses_per_cycle, misses_per_llc_miss,
                    last_cows_miss_count, cows_delta_miss, last_llc_miss_count, llc_delta_miss);

            last_print = clk;
            last_cows_miss_count = s_misses;
            last_llc_miss_count = (uint64_t)total_llc_misses;
        }
#endif

        m_stats_cows_miss_clk.push_back(clk);
    }
};


}; // namespace
