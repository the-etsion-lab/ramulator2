//#define DEBUG_COWS

#ifdef NDEBUG
#undef NDEBUG
#endif

#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>

#include "cows_cache.h"
#include "memory_system/memory_system.h"   // WI-019

#define PRINT_MISS_OVER_LLC 0

namespace Ramulator {

// initialize variables to illegal values, so we can flush out bugs
uint64_t CoWsCache::AddrParser::s_dram_page_bytes;
uint64_t CoWsCache::AddrParser::s_bytes_per_line;
uint32_t CoWsCache::AddrParser::s_nsets;
uint64_t CoWsCache::Line::bytes_per_line = 0;

static std::string addr_to_binary(Addr_t addr) {
    std::string result;
    int bits = sizeof(addr) * 8;
    for(int i = bits - 1; i >= 0; i--) {
        if(i!=0 && (i%8)==0)
            result += ' ';
        result += ((addr >> i) & 1) ? '1' : '0';
    }
    return result;
}

std::string CoWsCache::AddrParser::toString() const
{
    std::ostringstream os;

    os<<"AddrParser:\t"<<"dram_page_bytes="<<s_dram_page_bytes<<", page_bits="<<getDramPageBits()<<", page_mask="<<std::hex<<getDramPageAddrMask()<<std::dec<<std::endl;
    os<<"AddrParser:\t"<<"nsets="<<s_nsets<<", set_bit="<<getSetBits()<<", set_mask="<<std::hex<<getSetMask()<<std::dec<<std::endl;
    os<<"AddrParser:\t"<<"s_bytes_per_line="<<s_bytes_per_line<<std::endl;;
    os<<"AddrParser:\t\t"<<"addr     ="<<std::hex<<m_addr<<std::dec<<std::endl;
    os<<"AddrParser:\t\t"<<"page_num ="<<std::hex<<getPageNum()<<std::dec<<std::endl;
    os<<"AddrParser:\t\t"<<"tag      ="<<std::hex<<getTag()<<std::dec<<std::endl;
    os<<"AddrParser:\t\t"<<"set_idx  ="<<std::hex<<getSetID()<<std::dec<<std::endl;
    Addr_t page_num_bits = getPageNum() << getDramPageBits();
    Addr_t set_bits = getSetID() << getDramPageBits();
    Addr_t tag_bits = getTag() << (getDramPageBits() + getSetBits());
    os<<"AddrParser:\t\t"<<"addr_bits   ="<<addr_to_binary(m_addr)<<std::endl;
    os<<"AddrParser:\t\t"<<"pagenum_bits="<<addr_to_binary(page_num_bits)<<std::endl;
    os<<"AddrParser:\t\t"<<"tag_bits    ="<<addr_to_binary(tag_bits)<<std::endl;
    os<<"AddrParser:\t\t"<<"set_bits    ="<<addr_to_binary(set_bits)<<std::endl;

    return os.str();
}

std::string
CoWsCache::Line::toString() const
{
    std::ostringstream oss;

    uint64_t lo=0;
    uint64_t hi=0;

    for(uint64_t i=0; i<64; i++)
        lo |= (block_map[i]) ? 0x1 : 0x0;

    for(uint64_t i=64; i<127; i++)
        hi |= (block_map[i]) ? 0x1 : 0x0;

    oss<<"page_phys_addr=0x"<<std::hex<<page_phys_addr
        <<", "<<"valid="<<valid
        <<", map=0x"
        << std::setfill('0') << std::setw(8) << std::right << std::hex << hi << "_"
        << std::setfill('0') << std::setw(8) << std::right << std::hex << lo;

    return oss.str();
}

std::tuple<bool,bool,bool> CoWsCache::LRU_nohit::llc_hit(CacheSet_t& set, Line* page, uint32_t block_idx, bool is_write, Line* bits) const
{
    Line* b = bits ? bits : page;   // WI-020: written bits / dirty go to the page's Line; presence / LRU to the entry (page == entry for E = 1)
    // on writes we access the mapping in the cows cache to update the block map, so we need it.

    // miss? get the page's cows entry from memory
    bool miss = false;
    bool miss_not_handled = false;
    bool need_evict = false;
    auto tag = page->getTag();
    auto it = find_in_set(set, tag);

    if(it != set.end()) {
        // HIT. move the accessed line to MRU (tail of list)
        move_to_mru(set, it);
    }
    else {
        // MISS. we access the mapping the cows cache (and insert it if it's not there)
        miss = true;
        std::tie(it, need_evict) = alloc_line(set, page);
        if(it == set.end()) {
            // no victim available (e.g., all lines are pending). Cannot handle the miss.
            miss_not_handled = true;
        }
    }

    // a write and block bit not set? set it and mark the entry dirty
    if(!miss_not_handled && is_write && !b->getBlockID(block_idx)) {
        b->setBlockID(block_idx, true);
        b->setDirty(true);
    }

    return {miss, need_evict, miss_not_handled};
}

std::tuple<bool,bool,bool> CoWsCache::LRU_nohit::llc_miss(CacheSet_t& set, Line* page, uint32_t block_idx, bool is_write, Line* bits) const
{
    Line* b = bits ? bits : page;   // WI-020: written bits / dirty go to the page's Line; presence / LRU to the entry (page == entry for E = 1)
    auto tag = page->getTag();
    bool miss = false;
    bool miss_not_handled = false;
    bool need_evict = false;
    // on a miss we access the mapping the cows cache (and insert it if it's not there)
    auto it = find_in_set(set, tag);
    if(it != set.end()) {
        // HIT. move the accessed line to MRU (tail of list)
        move_to_mru(set, it);
    }
    else {
        miss = true;

        std::tie(it, need_evict) = alloc_line(set, page);
        if(it == set.end()) {
            // no victim available (e.g., all lines are pending). Cannot handle the miss.
            miss_not_handled = true;
        }
    }

    // we fetched the page rename data into the cache
    // on a write miss we need to make sure the the block is now renamed and set it dirty
    // on a read miss, no bits need updating.
    if(!miss_not_handled && is_write && !b->getBlockID(block_idx)) {
        b->setBlockID(block_idx, true);
        b->setDirty(true);
    }

    return {miss, need_evict, miss_not_handled};
}

std::tuple<bool,bool,bool> CoWsCache::LRU_nohit::llc_evict(CacheSet_t& set, Line* page, uint32_t block_idx, bool is_write, Line* bits) const
{
    Line* b = bits ? bits : page;   // WI-020: written bits / dirty go to the page's Line; presence / LRU to the entry (page == entry for E = 1)
    auto tag = page->getTag();
    bool miss = false;
    bool miss_not_handled = false;
    bool need_evict = false;
    auto it = find_in_set(set, tag);
    if(it != set.end()) {
        // HIT. move the accessed line to MRU (tail of list)
        move_to_mru(set, it);
    }
    else {
        // MISS. we access the mapping the cows cache (and insert it if it's not there)
        miss = true;
        std::tie(it, need_evict) = alloc_line(set, page);
        if(it == set.end()) {
            // no victim available (e.g., all lines are pending). Cannot handle the miss.
            miss_not_handled = true;
        }
    }

    // WI-004 D2: a dirty LLC writeback is the moment the block reaches the (new) page in DRAM: set its bit.
    // Done even if the entry could not be installed (C1): the entry is fetched and updated in the table anyway.
    if(is_write && !b->getBlockID(block_idx)) {
        b->setBlockID(block_idx, true);
        b->setDirty(true);
        m_cows_cache->s_bits_set++;
    }

    return {miss, need_evict, miss_not_handled};
}

CoWsCache::CoWsCache(uint32_t nlines,
                     uint32_t assoc,
                     uint32_t cache_line_bytes,
                     uint32_t dram_page_bytes,
                     bool always_miss,
                     uint32_t access_latency,
                     uint32_t dram_latency_on_translation,
                     CoWsCache::ReplPolicy* policy,
                     const CoWsStats& stats)
              : m_nlines(nlines),
                m_nsets(nlines/assoc),
                m_assoc(assoc),
                m_cache_line_bytes(cache_line_bytes),
                m_dram_page_bytes(dram_page_bytes),
                m_always_miss(always_miss),
                m_access_latency(access_latency),
                m_stats(stats),
                m_dram_latency_on_translation(dram_latency_on_translation),
                m_dram_page_bit_offset(CoWsCache::AddrParser::getDramPageBits()),
                m_dram_page_mask(CoWsCache::AddrParser::getDramPageAddrMask()),
                m_lines_in_llc(0),
                m_stats_cows2llc_valid(),
                m_stats_cows_miss_clk(),
                m_stats_set_access(m_nsets),
                m_stats_set_miss(m_nsets),
                m_perfect_cache(),
                m_cache_sets(m_nsets, CacheSet_t()),
                m_policy(policy)
{
    assert(is_power_of_2(nlines));
    assert(is_power_of_2(assoc));
    assert(is_power_of_2(m_cache_line_bytes));
    assert(is_power_of_2(m_dram_page_bytes));
    assert(is_power_of_2(m_nsets));

    // set global cache line parameters
    CoWsCache::Line::bytes_per_line = cache_line_bytes;
    CoWsCache::AddrParser::s_dram_page_bytes = dram_page_bytes;
    CoWsCache::AddrParser::s_bytes_per_line = cache_line_bytes;
    CoWsCache::AddrParser::s_nsets = m_nsets;

    m_policy->setCowsCache(this);

    std::cerr<<"# COWs cache: dram: "
             <<", dram page bytes="<<dram_page_bytes
             <<", dram_page_offset_bits="<<CoWsCache::AddrParser::getDramPageBits()
             <<", dram_page_offset_mask=0x"<<std::hex<<CoWsCache::AddrParser::getDramPageOffsetMask()<<std::dec
             <<", dram_page_addr_mask=0x"<<std::hex<<CoWsCache::AddrParser::getDramPageAddrMask()<<std::dec
             <<std::endl;

    std::cerr<<"# COWs cache: dimensions: "
             <<"cache line bytes="<<cache_line_bytes
            <<", nlines="<<m_nlines
            <<", sets="<<m_nsets
            <<", m_assoc="<<m_assoc
            <<", tag bits="<<Line::getTagBits()
            <<", data bits="<<CoWsCache::AddrParser::getNumBlocksPerPage()
             <<std::endl;

    auto cows_cache_tag_bytes = (m_nsets * m_assoc * Line::getTagBits())/8;
    auto cows_cache_data_bytes = (m_nsets * m_assoc * CoWsCache::AddrParser::getNumBlocksPerPage())/8; // 1 bit per block
    std::cerr<<"# COWs cache: bytes="
            <<"tag store="<<cows_cache_tag_bytes
            <<", data store="<<cows_cache_data_bytes
            <<", total="<<(cows_cache_tag_bytes + cows_cache_data_bytes)
            <<std::endl;
}

void CoWsCache::set_source_index_bits(uint32_t src_index_bits) {
    s_src_index_bits = src_index_bits;
    // WI-020: a region entry has one tag (log2 E bits shorter) and per page: source index, source valid, bitmap
    s_entry_bits = Line::getTagBits() - m_entry_shift + m_entry_pages * (src_index_bits + 1 + AddrParser::getNumBlocksPerPage());
    s_cache_bytes = ((uint64_t)m_nsets * m_assoc * s_entry_bits + 7) / 8;
    if (m_table_line_fetch) {   // WI-015 T1 (PI): tagless table entries, cows_table_entries_per_line per 64B table line
        std::cerr << "# COWs table-line fetch: " << m_entries_per_line << " entries per 64B table line (cache entry " << s_entry_bits
                  << " b incl. tag; table entry tagless)" << std::endl;
    }
    if (m_entry_pages == 1) {
    std::cerr<<"# COWs cache: entry bits="<<s_entry_bits
             <<" (tag+valid+dirty="<<Line::getTagBits()<<", src row index="<<src_index_bits<<", src valid=1"
             <<", bitmap="<<AddrParser::getNumBlocksPerPage()<<"), entries="<<(uint64_t)m_nsets * m_assoc
             <<", bytes="<<s_cache_bytes<<std::endl;
    } else {   // WI-020 (review nit): the region breakdown
    std::cerr<<"# COWs cache: entry bits="<<s_entry_bits
             <<" (tag+v+d="<<Line::getTagBits() - m_entry_shift<<", "<<m_entry_pages<<" x ("<<src_index_bits<<"+1+"
             <<AddrParser::getNumBlocksPerPage()<<")), entries="<<(uint64_t)m_nsets * m_assoc
             <<", bytes="<<s_cache_bytes<<std::endl;
    }
}

void CoWsCache::maybe_redirect(Request& req, bool is_fill) {
    AddrParser ap(req.addr);
    auto it = m_perfect_cache.find(ap.getPageAddr());
    if (it == m_perfect_cache.end()) {
        return;   // no entry (cannot happen on the LLC-miss path: the lookup creates it)
    }
    auto core_count = [&](int k) {   // WI-018 amendment: per-core counters (stats only)
        if (req.source_id >= 0) {
            if ((size_t)req.source_id >= m_core_fill_kind.size()) m_core_fill_kind.resize(req.source_id + 1, {0, 0, 0});
            m_core_fill_kind[req.source_id][k]++;
        }
    };
    if (it->second.getBlockID(AddrParser::getBlockIdx(req.addr))) {
        s_written_block_misses++;
        core_count(0);
        if (m_pair_stats) tag_pair(req);   // WI-040 (stats only): own row; pair = the page's source row
        return;   // written block: it lives in the page's own row
    }
    if (m_renamed_fraction < 1.0 &&
        (double)(mix64((uint64_t)ap.getPageNum() ^ 0xF4AC7105ull) >> 11) * 0x1.0p-53 >= m_renamed_fraction) {
        s_not_renamed_unwritten_misses++;
        core_count(2);
        return;   // page not renamed: its data lives in its own row
    }
    s_unwritten_block_misses++;
    core_count(1);
    if (m_placement == Placement::SELF) {
        return;   // today's model: the data is read from the own row
    }
    // Pool index by first-touch order (pool = #pages -> every page has its own source; pool = #pages/4 -> 4 pages per source),
    // source row = a fixed permutation of the pool index over all rows (random) or over the bank's rows (same_bank).
    uint64_t pool_idx = it->second.touch_order % m_source_pool;
    Addr_t src_page;
    uint64_t row_id;
    if (m_placement == Placement::RANDOM) {
        row_id = permute(pool_idx, std::countr_zero(m_total_rows));
        while (in_table_region((Addr_t)(row_id << AddrParser::getDramPageBits()))) {   // WI-019 R3: cycle-walk out of the table region
            row_id = permute(row_id, std::countr_zero(m_total_rows));                    // (exact: a bijection on the complement)
            s_src_rows_moved++;
        }
        src_page = (Addr_t)(row_id << AddrParser::getDramPageBits());   // 4KB-aligned linear address = one row anywhere
    } else {   // SAME_BANK: keep channel/rank/bankgroup/bank, replace the row field
        // Sources must be distinct only within a bank: per-bank first-touch order modulo min(pool, rows per bank), so pool >= #pages
        // never shares (also when pool > rows per bank). (Pool-based sharing, e.g. footprint/4, is a random-placement sensitivity.)
        // The bank is identified by the address bits between the page and the row field (channel/rank/bankgroup/bank under the
        // row-on-top mappings the startup probe accepts).
        Line& pl = it->second;
        if (pl.bank_touch_order < 0) {
            uint64_t bank = (uint64_t)ap.getPageNum() & ((1ull << (m_row_shift - AddrParser::getDramPageBits())) - 1);
            pl.bank_touch_order = (int64_t)m_bank_touch[bank]++;
        }
        uint64_t per_bank_pool = std::min<uint64_t>(m_rows_per_bank, m_source_pool);
        uint64_t row = permute((uint64_t)pl.bank_touch_order % per_bank_pool, std::countr_zero(m_rows_per_bank));
        Addr_t row_mask = (Addr_t)(m_rows_per_bank - 1) << m_row_shift;
        while (in_table_region((ap.getPageAddr() & ~row_mask) | (Addr_t)(row << m_row_shift))) {   // WI-019 R3 (exact, cycle walking)
            row = permute(row, std::countr_zero(m_rows_per_bank));
            s_src_rows_moved++;
        }
        src_page = (ap.getPageAddr() & ~row_mask) | (Addr_t)(row << m_row_shift);
        row_id = (uint64_t)src_page >> AddrParser::getDramPageBits();
    }
    if (m_used_source_rows.insert(row_id).second) {
        s_distinct_source_rows++;
    }
    if (m_pair_stats && m_placement == Placement::SAME_BANK) {   // WI-040 (stats only; review P2: cross-check the pure helper)
        if (source_page_pure(it->second, ap) != src_page) throw std::runtime_error("WI-040: source_page_pure != redirect source");
        req.cows_own_row = (int64_t)(src_page >> m_row_shift);
        req.cows_pair_row = (int64_t)(ap.getPageAddr() >> m_row_shift);
    }
    req.orig_addr = req.addr;
    req.addr = src_page | (req.addr & AddrParser::getDramPageOffsetMask());
    s_redirected_reads++;
    if (is_fill) {
        s_redirected_fills++;
    }
}

bool CoWsCache::renamed_pure(const AddrParser& ap) const {   // WI-040: exactly the test in maybe_redirect
    return !(m_renamed_fraction < 1.0 &&
             (double)(mix64((uint64_t)ap.getPageNum() ^ 0xF4AC7105ull) >> 11) * 0x1.0p-53 >= m_renamed_fraction);
}

Addr_t CoWsCache::source_page_pure(const Line& pl, const AddrParser& ap) const {   // WI-040: maybe_redirect's SAME_BANK arithmetic, no side effects
    if (m_placement != Placement::SAME_BANK || pl.bank_touch_order < 0) return (Addr_t)-1;   // source row never assigned -> never accessed
    uint64_t per_bank_pool = std::min<uint64_t>(m_rows_per_bank, m_source_pool);
    uint64_t row = permute((uint64_t)pl.bank_touch_order % per_bank_pool, std::countr_zero(m_rows_per_bank));
    Addr_t row_mask = (Addr_t)(m_rows_per_bank - 1) << m_row_shift;
    while (in_table_region((ap.getPageAddr() & ~row_mask) | (Addr_t)(row << m_row_shift))) row = permute(row, std::countr_zero(m_rows_per_bank));
    return (ap.getPageAddr() & ~row_mask) | (Addr_t)(row << m_row_shift);
}

void CoWsCache::tag_pair(Request& req) {   // WI-040: a request served from the page's own row (written block / write-back)
    AddrParser ap(req.addr);
    auto it = m_perfect_cache.find(ap.getPageAddr());
    if (it == m_perfect_cache.end() || !renamed_pure(ap)) return;
    Addr_t s = source_page_pure(it->second, ap);
    if (s == (Addr_t)-1) return;
    req.cows_own_row = (int64_t)(ap.getPageAddr() >> m_row_shift);
    req.cows_pair_row = (int64_t)(s >> m_row_shift);
}

void CoWsCache::fetch_line_siblings(Addr_t page_num, Clk_t ready_clk, bool on_evict) {
    // WI-015: the table read returned the whole 64B line = entries of the aligned pages [base, base + entries_per_line)
    // (base = page >> log2(epf) << log2(epf)); install the others in their own sets with the same ready time. Rename-independent.
    s_line_fetches++;
    Addr_t base = page_num & ~(Addr_t)(m_entries_per_line - 1);
    for(Addr_t q = base; q < base + (Addr_t)m_entries_per_line; q++) {
        if(q == page_num) continue;
        auto [pm, sib] = perfect_cache_lookup(q << AddrParser::getDramPageBits());
        auto& sset = m_cache_sets[(uint32_t)(q & AddrParser::getSetMask())];
        uint64_t writes_before = s_table_writes;
        int r = m_policy->install(sset, sib);
        s_line_sibling_victim_writes += s_table_writes - writes_before;   // T2: a dirty victim was written back to the table
        if(r == 0) {
            if (m_real_table) table_attach(sib, table_read(q, false));   // WI-019: same table line -> joins the demand's read
            else sib->setWhenReady(ready_clk);
            sib->setPending(true);
            m_pending_lines.push_back(sib);
            sib->prefetched = true;
            sib->prefetched_on_evict = on_evict;
            s_line_siblings_installed++;
        } else if(r == 1) {
            s_line_siblings_present++;
        } else {
            s_line_siblings_dropped++;
        }
    }
}

void CoWsCache::check_pending_lines(Clk_t clk) {
    m_now = clk;   // WI-019: completion time of table reads (the memory callback runs between LLC ticks)
    for(auto it = m_pending_lines.begin(); it != m_pending_lines.end(); ) {
        auto* line = *it;
        if(line->checkIfReady(clk)) {
            // this line is ready now, we can remove it from the pending list
            (*it)->setPending(false);
            it = m_pending_lines.erase(it);
        }
        else {
            // this line is still not ready, keep it in the pending list
            ++it;
        }
    }
}
// ---- WI-019: real table requests ----
CoWsCache::TokenPtr CoWsCache::table_read(Addr_t page_num, bool demand) {
    Addr_t a = table_line_addr(page_num);
    auto it = m_pending_table.find(a);
    if (it != m_pending_table.end()) {   // the line is already being read: join it (one READ per pending line)
        if (demand) s_table_token_joins++;
        return it->second;
    }
    auto t = std::make_shared<TableToken>();
    t->created_clk = m_now;
    m_pending_table[a] = t;
    s_table_tokens++;
    Request r(a, Request::Type::Read, -1, [this, t, a](Request& req) {   // review R2: completion goes to the token, not to LLC::receive()
        t->done = true;
        t->done_clk = m_now;
        for (Line* l : t->lines) {
            if (l->tok == t) l->setWhenReady(m_now);   // ready from now; check_pending_lines clears the pending state
        }
        m_token_waiters_hist[t->waiters]++;
        s_table_reads_done++;
        s_table_read_e2e_sum += m_now - t->created_clk;
        s_token_waiters_sum += t->waiters;
        s_table_read_e2e_mean = (float)s_table_read_e2e_sum / s_table_reads_done;
        s_token_waiters_mean = (float)s_token_waiters_sum / s_table_reads_done;
        auto pit = m_pending_table.find(a);
        if (pit != m_pending_table.end() && pit->second == t) m_pending_table.erase(pit);
        for (auto& wp : t->parents) {   // WI-020: a combined token is done when all its parts are
            auto p = wp.lock();
            if (!p || p->done) continue;
            bool all = true;
            for (auto& q : p->parts) all = all && q->done;
            if (!all) continue;
            p->done = true;
            p->done_clk = m_now;
            for (Line* l : p->lines) if (l->tok == p) l->setWhenReady(m_now);
            m_token_waiters_hist[p->waiters]++;
        }
    });
    r.is_cows_table = true;
    if (m_table_issue_delay > 0 && m_in_llc_miss) {   // WI-034: released d cycles after the lookup
        m_table_delayed.push_back({m_now, m_now + m_table_issue_delay, r}); s_table_read_delayed++;
    } else {
        m_table_queue.push_back(r);
    }
    return t;
}

void CoWsCache::loc_access(Addr_t page_num, bool real_present, Clk_t clk) {   // WI-033 (stats only)
    uint64_t g = page_num >> m_entry_shift;
    if (m_loc_shadow[0].sets.empty()) for (auto& s : m_loc_shadow) s.sets.resize(m_nsets);
    for (int w = 0; w < kLocWindows; w++) {
        auto& sh = m_loc_shadow[w];
        auto& set = sh.sets[g % m_nsets];
        auto it = std::find(set.begin(), set.end(), g);
        bool shit = it != set.end();
        if (shit) { set.erase(it); set.push_back(g); }   // MRU at the back
        else {
            std::vector<uint64_t> nb;
            switch (w) {
                case 0: nb = {g + 1}; break;
                case 1: if (g >= 1) nb.push_back(g - 1); nb.push_back(g + 1); break;
                case 2: for (int64_t d = -2; d <= 2; d++) if (d != 0 && (int64_t)g + d >= 0) nb.push_back(g + d); break;
                case 3: for (uint64_t x = g & ~3ull; x < (g & ~3ull) + 4; x++) if (x != g) nb.push_back(x); break;
                default: for (uint64_t x = g & ~7ull; x < (g & ~7ull) + 8; x++) if (x != g) nb.push_back(x); break;
            }
            nb.push_back(g);   // the demand entry last (MRU)
            for (uint64_t x : nb) {
                auto& s2 = sh.sets[x % m_nsets];
                auto j = std::find(s2.begin(), s2.end(), x);
                if (j != s2.end()) { if (x == g) { s2.erase(j); s2.push_back(x); } continue; }
                if (s2.size() >= m_assoc) s2.pop_front();
                s2.push_back(x);
            }
        }
        if (shit && !real_present) s_loc_avoided[w]++;
        if (!shit && real_present) s_loc_extra[w]++;
    }
    if (m_loc_b1) loc_b1(g, real_present);   // WI-033 B1
    if (real_present) { s_loc_real_hits++; return; }
    s_loc_real_misses++;   // a table read
    int stream = m_loc_core;
    auto p = m_loc_prev.find(stream);
    if (p != m_loc_prev.end()) {
        uint64_t d = g > p->second ? g - p->second : p->second - g;
        s_loc_dist[d == 0 ? 0 : d == 1 ? 1 : d == 2 ? 2 : d <= 4 ? 3 : d <= 16 ? 4 : d <= 256 ? 5 : 6]++;
    }
    m_loc_prev[stream] = g;
    for (int64_t d : {-2, -1, 1, 2}) {   // resolve earlier reads waiting for a +-2 neighbour (this read is their neighbour)
        if ((int64_t)g + d < 0) continue;
        auto q = m_loc_pending.find(g + d);
        if (q == m_loc_pending.end()) continue;
        for (Clk_t t : q->second) { Clk_t dt = clk - t; s_loc_ttn[dt < 100 ? 0 : dt < 300 ? 1 : dt < 1000 ? 2 : 3]++; }
        m_loc_pending.erase(q);
    }
    m_loc_pending[g].push_back(clk);
}

bool CoWsCache::loc_real_present(uint64_t g) {   // WI-033 B1: read-only lookup of entry g in the real cache
    const auto& set = m_cache_sets[g & (m_nsets - 1)];
    uint64_t tag = g >> AddrParser::getSetBits();
    for (const Line* l : set) if (l->getTag() == tag) return true;
    return false;
}

static void loc_window(int kind, uint64_t g, std::vector<uint64_t>& nb) {   // 0 +1, 1 +-2, 2 al4, 3 al8
    nb.clear();
    switch (kind) {
        case 0: nb.push_back(g + 1); break;
        case 1: for (int64_t d = -2; d <= 2; d++) if (d != 0 && (int64_t)g + d >= 0) nb.push_back(g + d); break;
        case 2: for (uint64_t x = g & ~3ull; x < (g & ~3ull) + 4; x++) if (x != g) nb.push_back(x); break;
        default: for (uint64_t x = g & ~7ull; x < (g & ~7ull) + 8; x++) if (x != g) nb.push_back(x); break;
    }
}

void CoWsCache::loc_b1(uint64_t g, bool real_present) {   // WI-033 B1 (stats only)
    std::vector<uint64_t> nb;
    if (m_loc_lru[0].sets.empty()) {
        for (auto& s : m_loc_lru) s.sets.resize(m_nsets);
        const size_t caps[3] = {64, 256, 1024};
        for (int i = 0; i < kBufCfgs; i++) { m_loc_buf[i].cap = caps[i % 3]; m_loc_buf[i].win = i < 3 ? 1 : 3; }
    }
    const int lru_kind[kLruWindows] = {0, 1, 2};
    for (int w = 0; w < kLruWindows; w++) {   // LRU insertion
        auto& sh = m_loc_lru[w];
        auto& set = sh.sets[g % m_nsets];
        auto it = std::find(set.begin(), set.end(), g);
        bool shit = it != set.end();
        if (shit) { set.erase(it); set.push_back(g); }
        else {
            if (set.size() >= m_assoc) set.pop_front();
            set.push_back(g);   // demand entry at MRU
            loc_window(lru_kind[w], g, nb);
            for (uint64_t x : nb) {
                auto& s2 = sh.sets[x % m_nsets];
                if (std::find(s2.begin(), s2.end(), x) != s2.end()) continue;
                if (s2.size() >= m_assoc) s2.pop_front();   // the LRU entry leaves, the neighbour takes the LRU end
                s2.push_front(x);
            }
        }
        if (shit && !real_present) s_lru_avoided[w]++;
        if (!shit && real_present) s_lru_extra[w]++;
    }
    if (real_present) return;
    for (int i = 0; i < kBufCfgs; i++) {   // side buffers: only real misses matter
        auto& b = m_loc_buf[i];
        if (b.in.count(g)) {   // avoided: g moves to the main (= real) cache; no read, no neighbour fetch
            s_buf_avoided[i]++; if (m_loc_core < 0) s_buf_avoided_evict[i]++;
            b.in.erase(g); b.q.erase(std::find(b.q.begin(), b.q.end(), g));
            continue;
        }
        for (auto it = b.q.begin(); it != b.q.end();) {   // B-N1: drop buffer entries that are in the real cache by now
            if (loc_real_present(*it)) { b.in.erase(*it); it = b.q.erase(it); } else ++it;
        }
        loc_window(b.win, g, nb);
        for (uint64_t x : nb) {
            if (b.in.count(x) || loc_real_present(x)) continue;
            if (b.q.size() >= b.cap) { b.in.erase(b.q.front()); b.q.pop_front(); }
            b.q.push_back(x); b.in.insert(x);
        }
    }
}

void CoWsCache::trace_open(const std::string& path) {   // WI-035 (stats only)
    m_trace = std::fopen(path.c_str(), "wb");
    if (!m_trace) throw std::runtime_error("WI-035: cannot open cows_lookup_trace " + path);
    struct __attribute__((packed)) Hdr { char magic[8]; uint32_t version, record_size, entry_shift, nsets, assoc, entry_pages; } h;
    std::memcpy(h.magic, "COWSTRC1", 8); h.version = 2; h.record_size = 16; h.entry_shift = m_entry_shift; h.nsets = m_nsets;
    h.assoc = m_assoc; h.entry_pages = m_entry_pages;
    std::fwrite(&h, sizeof h, 1, m_trace);
    m_trace_buf.reserve(1 << 20);
}

void CoWsCache::trace_rec(Clk_t clk, Addr_t page_num, int core, uint8_t kind, uint8_t outcome) {   // WI-035
    if (page_num >= (1ull << 32)) throw std::runtime_error("WI-035 A-N1: physical page number does not fit 32 bits");
    uint8_t r[16]; uint64_t c = clk; uint32_t p = (uint32_t)page_num; int8_t co = (int8_t)core;
    std::memcpy(r, &c, 8); std::memcpy(r + 8, &p, 4); std::memcpy(r + 12, &co, 1); r[13] = kind; r[14] = outcome; r[15] = kind == 0 ? m_loc_tag : 0;   // WI-038
    m_trace_buf.insert(m_trace_buf.end(), r, r + 16);
    if (m_trace_buf.size() >= (1 << 20)) { std::fwrite(m_trace_buf.data(), 1, m_trace_buf.size(), m_trace); m_trace_buf.clear(); }
}

void CoWsCache::trace_close() {   // WI-035
    if (!m_trace) return;
    std::fwrite(m_trace_buf.data(), 1, m_trace_buf.size(), m_trace); m_trace_buf.clear(); std::fclose(m_trace); m_trace = nullptr;
}

void CoWsCache::loc_finalize() {   // WI-033: table reads never followed by a +-2 neighbour read
    for (auto& [g, v] : m_loc_pending) s_loc_ttn[4] += v.size();
    m_loc_pending.clear();
    uint64_t n = 0; for (auto x : s_loc_ttn) n += x;   // review L1: every post-warmup table read is resolved or `never`
    if (n != s_loc_real_misses) throw std::runtime_error("WI-033 L1: time-to-neighbour total != table reads");
}

CoWsCache::Line* CoWsCache::region_line(Addr_t page_num) {   // WI-020
    Addr_t g = page_num >> m_entry_shift;
    auto it = m_region_lines.find(g);
    if (it != m_region_lines.end()) return &it->second;
    Line& l = m_region_lines[g];
    l.setPageAddr(g << AddrParser::getDramPageBits());   // set / tag from g
    l.setValid(true);
    return &l;
}

void CoWsCache::evict_region(Line* v) {   // WI-020 review Z1/Z2/Z5: write only the dirty covered table lines; touched-pages histogram
    Addr_t g = v->pageAddr() >> AddrParser::getDramPageBits();
    Addr_t base = g << m_entry_shift;
    bool line_dirty[2] = {false, false};
    for (Addr_t q = base; q < base + m_entry_pages; q++) {
        auto it = m_perfect_cache.find(q << AddrParser::getDramPageBits());
        if (it != m_perfect_cache.end() && it->second.isDirty()) {
            it->second.setDirty(false);
            line_dirty[(q - base) >> 2] = true;
        }
    }
    for (int k = 0; k < 2; k++) {
        if (!line_dirty[k]) continue;
        s_table_writes++;
        s_region_dirty_line_writes++;
        if (m_real_table) table_write(base + 4 * k);
    }
    uint32_t n = __builtin_popcount(v->touched_mask);
    s_region_touched_hist[std::min<uint32_t>(n, 8)]++;
    s_region_touched_sum += n;
    s_region_evictions++;
    v->touched_mask = 0;
}

CoWsCache::TokenPtr CoWsCache::region_table_read(Addr_t page_num) {
    if (m_entry_pages <= 4) return table_read(page_num, true);   // E = 4: the aligned 4 pages are exactly one table line
    Addr_t base = (page_num >> m_entry_shift) << m_entry_shift;
    auto t1 = table_read(base, true), t2 = table_read(base + 4, true);
    auto p = std::make_shared<TableToken>();
    p->created_clk = m_now;
    p->parts = {t1, t2};
    t1->parents.push_back(p);
    t2->parents.push_back(p);
    if (t1->done && t2->done) { p->done = true; p->done_clk = m_now; }
    return p;
}

void CoWsCache::table_attach(Line* line, const TokenPtr& t) {
    line->tok = t;
    t->lines.push_back(line);
    line->setWhenReady(NOT_READY);
}

void CoWsCache::table_write(Addr_t page_num) {   // one masked 64B WRITE per table-write event (no coalescing)
    Request r(table_line_addr(page_num), Request::Type::Write);
    r.is_cows_table = true;
    m_table_queue.push_back(r);
    s_table_writes_issued++;
}

void CoWsCache::issue_table_requests(IMemorySystem* ms) {   // every LLC tick; refusals (queue full) retry next tick
    while (!m_table_delayed.empty() && m_table_delayed.front().release <= m_now) {   // WI-034: release in order
        auto& d = m_table_delayed.front();
        if (m_now != d.release) s_table_delay_violations++;   // must be released exactly at lookup + d (LLC ticks every cycle)
        d.r.cows_lookup_clk = d.lookup;   // stats only
        m_table_queue.push_back(d.r); m_table_delayed.pop_front();
    }
    for (auto it = m_table_queue.begin(); it != m_table_queue.end(); ) {
        bool is_read = it->type_id == Request::Type::Read;
        Clk_t lk = it->cows_lookup_clk;
        if (ms->send(*it)) {
            if (m_table_issue_delay > 0 && is_read && lk >= 0) { s_lookup_to_send_sum += m_now - lk; s_lookup_to_send_n++;
                s_lookup_to_send_mean = (float)s_lookup_to_send_sum / s_lookup_to_send_n; }
            it = m_table_queue.erase(it);
        } else {
            if (it->type_id == Request::Type::Read) s_table_read_retries++; else s_table_write_retries++;
            ++it;
        }
    }
}

std::tuple<bool, CoWsCache::Line*> CoWsCache::perfect_cache_lookup(Addr_t page_addr)
{
    CoWsCache::Line* line = nullptr;

    bool miss = false;

    auto it = m_perfect_cache.find(page_addr);
    if(it == m_perfect_cache.end()) {
        // insert new line and set mapping
        Line& newline = m_perfect_cache[page_addr];
        assert(newline.getNumBlocks() == 0); // make sure it's a fresh line.

        newline.setPageAddr(page_addr);
        newline.setValid(true);
        newline.touch_order = m_next_touch++;   // WI-013
        s_tracked_pages++;

        line = &newline;
        miss = true;
    }
    else {
        line = &it->second;
        miss=false;
    }
    return {miss, line};
}

// this function is here as a placeholder for collecting statistics and calling the ReplPolicy hit method
std::tuple<bool, uint32_t, bool> CoWsCache::llc_hit(Addr_t baddr, bool is_write, Clk_t clk, int total_llc_misses)
{
    if (m_entry_pages > 1 && is_write) throw std::runtime_error("WI-020: llc_hit (unused today) is not region-aware");
    // on read hit we don't need to access the cows cache at all.
    if(!is_write) {
        return {true, 0, false};
    }

    AddrParser ap(baddr);
    auto page_addr = ap.getPageAddr();
    auto page_num = ap.getPageNum();
    auto set_idx = ap.getSetID();
    uint32_t block_idx = CoWsCache::AddrParser::getBlockIdx(baddr);

    // get page data from main db
    auto [perf_miss, page] = perfect_cache_lookup(page_addr);

    // miss latency is at least a cows cache access latency
    uint32_t latency = m_access_latency;

    //
    // access cows cache
    //
    // tell the replacement policy we have an llc write hit
    auto& set = m_cache_sets[set_idx];   // WI-004 D1: the real set, not a copy

    auto [cows_cache_miss, cows_cache_evicted, miss_not_handled] = m_policy->llc_hit(set, page, block_idx, is_write);
    if(miss_not_handled) {
        s_miss_not_handled++;
        s_miss_not_handled_on_llc_hit++;
        // the miss cannot be handled (e.g., all lines in the set are pending). For simplicity we treat it as a miss and retry later.
        return {true, 0, true};
    }
    s_cows_cycles_self += m_access_latency;   // WI-004 C2: handled lookups only
    if(!cows_cache_miss && page->prefetched) {   // WI-015: the sibling fetched with a table line saved a table read
        page->prefetched = false;
        s_prefetch_useful++;
        if(page->prefetched_on_evict) s_prefetch_useful_evictpath++;   // T5
    }
    if(m_always_miss) {
        cows_cache_miss = true;
    }

    if(PRINT_MISS_OVER_LLC && s_misses > total_llc_misses) {
        printf("llc_hit[clk=%lu]: baddr=0x%lx, is_write=%d (s_misses=%lu, llc_misses=%d)\t[perf/miss=%d/%d, s_access=%lu, on_llc_miss=%lu, on_llc_hit=%lu, on_llc_evict=%lu]\n",
                clk, baddr, (int)is_write, s_misses, total_llc_misses, perf_miss, cows_cache_miss, s_access, s_misses_on_llc_miss, s_misses_on_llc_hit, s_misses_on_llc_evict);
    }

    // gather cows stats
    ++s_access;
    ++s_accesses_on_llc_hit;
    m_stats_set_access[set_idx]++;

    // hit-under-miss?
    if(!cows_cache_miss && !page->checkIfReady(clk)) {   // WI-004 C2: ready iff clk >= ready_clk

        cows_cache_miss = true;
        assert(page->getWhenReady() > clk);
        if (m_real_table && page->tok && !page->tok->done) {   // WI-019 R1/R4: wait on the in-flight table read, never NOT_READY - clk
            latency = m_access_latency;
            m_last_token = page->tok;
        } else {
            latency = std::max<Clk_t>(m_access_latency, page->getWhenReady() - clk);   // WI-004 C2
        }

        s_half_misses_on_llc_hit++;
        s_half_misses++;
    }
    // real miss?
    else if(cows_cache_miss) {
        ++s_misses;
        ++s_misses_on_llc_hit;
        m_stats_set_miss[set_idx]++;

        track_misses(clk, total_llc_misses);

        // miss latency is at least a cows cache access latency
        s_table_reads++;   // WI-004 D3
        if (m_real_table) {   // WI-019 R4: no fixed latency; the entry and the LLC request wait on the table read
            m_last_token = table_read(page_num, true);
            table_attach(page, m_last_token);
        } else {
            latency += get_dram_latency_on_translation(page_num);
            page->setWhenReady(clk + latency);
        }
        page->setPending(true);
        m_pending_lines.push_back(page);
        if(m_table_line_fetch) {   // WI-015
            fetch_line_siblings(page_num, m_real_table ? NOT_READY : clk + latency, false);
        }
    }
    else {
        ++s_hits;
    }

    s_cows_cycles += latency;

    return {cows_cache_miss, latency, false};
}

std::tuple<bool, uint32_t, bool> CoWsCache::llc_miss(Addr_t baddr, bool is_write, Clk_t clk, int total_llc_misses)
{
    if (m_last_token) throw std::runtime_error("WI-019 review B1: a table token was not taken by the LLC before the next lookup");
    struct InMiss { bool& f; InMiss(bool& x) : f(x) { f = true; } ~InMiss() { f = false; } } in_miss_guard(m_in_llc_miss);   // WI-034
    AddrParser ap(baddr);
    auto page_addr = ap.getPageAddr();
    auto page_num = ap.getPageNum();
    auto set_idx = ap.getSetID();
    uint32_t block_idx = CoWsCache::AddrParser::getBlockIdx(baddr);

    // miss latency is at least a cows cache access latency
    uint32_t latency = m_access_latency;

    // get page data from main db
    auto [perf_miss, page] = perfect_cache_lookup(page_addr);
    Line* entry = page;   // WI-020: the CoWs-cache entry (the region Line for E > 1)
    if (m_entry_pages > 1) {
        entry = region_line(page_num);
        set_idx = entry->getSetID();
    }

    //
    // now update the real cache we had a miss
    //
    auto& set = m_cache_sets[set_idx];

    // WI-004 D2: an LLC write miss is a write-allocate *fill* (a read of the block); the bit is set only when the dirty
    // line is written back (llc_evict). is_write is used for stats only.
    auto [cows_cache_miss, cows_cache_evicted, miss_not_handled] = m_policy->llc_miss(set, entry, block_idx, false, page);
    if (m_trace)   // WI-035 (stats only): after the real policy call; a not-handled lookup moves nothing (A-N2) and is retried with its own record
        trace_rec(clk, page_num, m_loc_core, 0, miss_not_handled ? 3 : cows_cache_miss ? 1 : (!entry->checkIfReady(clk) ? 2 : 0));
    if(is_write && !miss_not_handled) {
        s_lookups_write_alloc++;
    }
    if (m_loc_stats && !miss_not_handled) {   // WI-033 (stats only; a not-handled miss is retried and counted then)
        if (m_loc_core < 0) throw std::runtime_error("WI-033 review D3: llc_miss without a valid source core");
        loc_access(page_num, !cows_cache_miss, clk);
    }
    if(miss_not_handled) {
        s_miss_not_handled++;
        s_miss_not_handled_on_llc_miss++;
        // the miss cannot be handled (e.g., all lines in the set are pending). For simplicity we treat it as a miss and retry later.
        return {true, 0, true}; // treat it as a miss, but return the latency of just accessing the cows cache. The caller should retry this access later.
    }
    s_cows_cycles_self += m_access_latency;   // WI-004 C2: handled lookups only
    if (m_entry_pages > 1) {
        entry->touched_mask |= 1u << (page_num & (m_entry_pages - 1));   // WI-020 Z5: covered pages touched while resident
        if (page->getPending()) throw std::runtime_error("WI-020 Z1: a non-head page Line is pending");
    }
    if(!cows_cache_miss && page->prefetched) {   // WI-015: the sibling fetched with a table line saved a table read
        page->prefetched = false;
        s_prefetch_useful++;
        if(page->prefetched_on_evict) s_prefetch_useful_evictpath++;   // T5
    }
    if(m_always_miss) {
        cows_cache_miss = true;
    }

    if(PRINT_MISS_OVER_LLC && s_misses > total_llc_misses) {
        printf("llc_miss[clk=%lu]: baddr=0x%lx, is_write=%d (s_misses=%lu, llc_misses=%d)\t[perf/miss=%d/%d, s_access=%lu, on_llc_miss=%lu, on_llc_hit=%lu, on_llc_evict=%lu]\n",
                clk, baddr, (int)is_write, s_misses, total_llc_misses,  perf_miss, cows_cache_miss, s_access, s_misses_on_llc_miss, s_misses_on_llc_hit, s_misses_on_llc_evict);
    }

    ++s_access;
    ++s_accesses_on_llc_miss;
    m_stats_set_access[set_idx]++;

    // hit-under-miss?
    if(!cows_cache_miss && !entry->checkIfReady(clk)) {   // WI-004 C2: ready iff clk >= ready_clk
        cows_cache_miss = true;
        if(entry->getWhenReady() <= clk) {
            fprintf(stderr, "Error: page should not be ready yet. clk=%lu, when_ready=%lu\n", clk, entry->getWhenReady());
        }
        assert(entry->getWhenReady() > clk);
        if (m_real_table && entry->tok && !entry->tok->done) {   // WI-019 R1/R4: wait on the in-flight table read, never NOT_READY - clk
            latency = m_access_latency;
            m_last_token = entry->tok;
        } else {
            latency = std::max<Clk_t>(m_access_latency, entry->getWhenReady() - clk);   // WI-004 C2
        }

        s_half_misses_on_llc_miss++;
        s_half_misses++;
    }
    // real miss?
    else if(cows_cache_miss) {
        ++s_misses;
        ++s_misses_on_llc_miss;
        m_stats_set_miss[set_idx]++;

        track_misses(clk, total_llc_misses);

        s_table_reads += (m_entry_pages > 4) ? 2 : 1;   // WI-004 D3; WI-020: E = 8 reads 2 table lines
        if (m_real_table) {   // WI-019 R4: no fixed latency; the entry and the LLC request wait on the table read
            m_last_token = region_table_read(page_num);
            table_attach(entry, m_last_token);
        } else {
            latency += get_dram_latency_on_translation(page_num);
            entry->setWhenReady(clk + latency);
        }
        entry->setPending(true);
        m_pending_lines.push_back(entry);
        if(m_table_line_fetch) {   // WI-015
            fetch_line_siblings(page_num, m_real_table ? NOT_READY : clk + latency, false);
        }
    }
    else {
        ++s_hits;
    }

    s_cows_cycles += latency;

    return {cows_cache_miss, latency, false};
}

void foo_break() { printf("breaking here\n"); }

std::tuple<bool, uint32_t, bool> CoWsCache::llc_evict(Addr_t baddr, bool evict_dirty, Clk_t clk, int total_llc_misses)
{
    if (m_last_token) throw std::runtime_error("WI-019 review B1: a table token was not taken by the LLC before the next lookup");
    AddrParser ap(baddr);
    auto page_addr = ap.getPageAddr();
    auto page_num = ap.getPageNum();
    auto set_idx = ap.getSetID();
    uint32_t block_idx = CoWsCache::AddrParser::getBlockIdx(baddr);

    uint32_t latency = 0;

    auto [perf_miss, page] = perfect_cache_lookup(page_addr);
    Line* entry = page;   // WI-020: the CoWs-cache entry (the region Line for E > 1)
    if (m_entry_pages > 1) {
        entry = region_line(page_num);
        set_idx = entry->getSetID();
    }

    //
    // now update the real cache we had a miss
    //
    latency += m_access_latency;

    auto& set = m_cache_sets[set_idx];   // WI-004 D1: the real set, not a copy

    auto [cows_cache_miss, cows_cache_evicted, miss_not_handled] = m_policy->llc_evict(set, entry, block_idx, evict_dirty, page);
    if (m_trace)   // WI-035 (stats only)
        trace_rec(clk, page_num, -1, 1, miss_not_handled ? 3 : cows_cache_miss ? 1 : (!entry->checkIfReady(clk) ? 2 : 0));
    if (m_loc_stats) loc_access(page_num, !cows_cache_miss && !miss_not_handled, clk);   // WI-033 (stats only; write-back stream)
    if(miss_not_handled) {
        s_miss_not_handled++;
        s_miss_not_handled_on_llc_evict++;
        // WI-004 C1: a writeback cannot be retried (the LLC victim is gone). The entry is fetched from the table and
        // updated there without being installed (bit/dirty already set by the policy): charge the table latency.
        if (m_real_table) m_last_token = table_read(page_num, true);   // WI-019 R4: the writeback waits on this read
        else latency += get_dram_latency_on_translation(page_num);
        s_cows_cycles += latency;
        s_table_reads++;
        if(page->isDirty()) {   // updated in place in the table: one table write, the entry is clean afterwards
            page->setDirty(false);
            s_table_writes++;
            if (m_real_table) table_write(page_num);   // WI-019
        }
        return {true, latency, true};
    }
    s_cows_cycles_self += m_access_latency;   // WI-004 C2: handled lookups only
    if (m_entry_pages > 1) {
        entry->touched_mask |= 1u << (page_num & (m_entry_pages - 1));   // WI-020 Z5: covered pages touched while resident
        if (page->getPending()) throw std::runtime_error("WI-020 Z1: a non-head page Line is pending");
    }
    if(!cows_cache_miss && page->prefetched) {   // WI-015: the sibling fetched with a table line saved a table read
        page->prefetched = false;
        s_prefetch_useful++;
        if(page->prefetched_on_evict) s_prefetch_useful_evictpath++;   // T5
    }
    if(m_always_miss) {
        cows_cache_miss = true;
    }

    if(PRINT_MISS_OVER_LLC && s_misses > total_llc_misses) {
        printf("llc_evict[clk=%lu]: baddr=0x%lx, is_write=%d (s_misses=%lu, llc_misses=%d)\t[perf/miss=%d/%d, s_access=%lu, on_llc_miss=%lu, on_llc_hit=%lu, on_llc_evict=%lu]\n",
                clk, baddr, (int)false, s_misses, total_llc_misses, perf_miss, cows_cache_miss, s_access, s_misses_on_llc_miss, s_misses_on_llc_hit, s_misses_on_llc_evict);
    }

    ++s_access;
    ++s_accesses_on_llc_evict;
    m_stats_set_access[set_idx]++;

    // hit-under-miss?
    if(!cows_cache_miss && !entry->checkIfReady(clk)) {   // WI-004 C2: ready iff clk >= ready_clk
        cows_cache_miss = true;
        assert(entry->getWhenReady() > clk);
        if (m_real_table && entry->tok && !entry->tok->done) {   // WI-019 R1/R4: wait on the in-flight table read, never NOT_READY - clk
            latency = m_access_latency;
            m_last_token = entry->tok;
        } else {
            latency = std::max<Clk_t>(m_access_latency, entry->getWhenReady() - clk);   // WI-004 C2
        }

        s_half_misses_on_llc_evict++;
        s_half_misses++;
    }
    // real miss?
    else if(cows_cache_miss) {
        ++s_misses;
        ++s_misses_on_llc_evict;
        m_stats_set_miss[set_idx]++;

        track_misses(clk, total_llc_misses);

        s_table_reads += (m_entry_pages > 4) ? 2 : 1;   // WI-004 D3; WI-020: E = 8 reads 2 table lines
        if (m_real_table) {   // WI-019 R4: no fixed latency; the entry and the LLC request wait on the table read
            m_last_token = region_table_read(page_num);
            table_attach(entry, m_last_token);
        } else {
            latency += get_dram_latency_on_translation(page_num);
            entry->setWhenReady(clk + latency);
        }
        entry->setPending(true);
        m_pending_lines.push_back(entry);
        if(m_table_line_fetch) {   // WI-015
            fetch_line_siblings(page_num, m_real_table ? NOT_READY : clk + latency, true);
        }
    }
    else {
        ++s_hits;
    }

    s_cows_cycles += latency;

    return {cows_cache_miss, latency, false};
}

void CoWsCache::fini()
{
    static char outbuf[1024];

    if(m_stats.stats_fname.size() == 0) // no stats
        return;

    // dump stat: fraction on entries in LLC that also exist in CoWs cache
    {
        auto of = std::ofstream(m_stats.stats_fname + ".frac-of-entries");

        std::cout<<"# Dumping CoWs stats"<<std::endl;
        of<<"# CoWs stats"<<std::endl;
        for(auto it : m_stats_cows2llc_valid) {
            auto cows = it.first;
            auto llc = it.second;
            float ratio = (1.0*cows) / llc;

            snprintf(outbuf, 1024, "%12u%12u%12.3f", cows, llc, ratio);
            of<<outbuf<<std::endl;
        }
    }

    // dump stat: cycles between misses
    {
        std::map<Clk_t, size_t> diff_histogram;
        size_t diff_count = 0;
        auto of = std::ofstream(m_stats.stats_fname + ".cycles-between-misses");

        std::cout<<"# Dumping CoWs stats"<<std::endl;
        of<<"# CoWs stats"<<std::endl;
        Clk_t prev_clk = 0;
        for(auto it : m_stats_cows_miss_clk) {
            auto clk = it;
            auto diff = clk - prev_clk;
            prev_clk = clk;

            diff_histogram[diff]++;
            diff_count++;

            snprintf(outbuf, 1024, "%12ld%12ld", clk, diff);
            of<<outbuf<<std::endl;
        }
        of.close();

        of = std::ofstream(m_stats.stats_fname + ".cycles-between-misses-cdf");
        size_t cumulative_count = 0;
        for (const auto& [latency, count] : diff_histogram) {
            cumulative_count += count;

            const double pdf = diff_count == 0 ? 0.0 : static_cast<double>(count) / diff_count;
            const double cdf = diff_count == 0 ? 0.0 : static_cast<double>(cumulative_count) / diff_count;

            of << latency << "\t\t\t" << pdf << "\t\t\t" << cdf << std::endl;
        }
        of.close();
    }

    // dump stat: set popularity
    {
        auto of = std::ofstream(m_stats.stats_fname + ".set-popularity");

        std::cout<<"# Dumping CoWs stats"<<std::endl;
        of<<"# CoWs stats"<<std::endl;
        of<<"# CoWs access: "<<s_access<<std::endl;
        of<<"# CoWs hits: "<<s_hits<<std::endl;
        of<<"# CoWs miss: "<<s_misses<<std::endl;
        of<<"# SetID   Accesses[set]     Misses[set]"<<std::endl;
        for(uint32_t set=0; set<m_nsets; set++) {
            snprintf(outbuf, 1024, "%12u%12lu%12lu", set, m_stats_set_access[set], m_stats_set_miss[set]);
            of<<outbuf<<std::endl;
        }
    }
}

}; // namespace
