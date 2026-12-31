// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host check for the batching rules in vm-batch-wimg-tlb-and-cache-maintenance.patch:
// non-UPL chunking, Pass 2 native full-TLBI cutoff / coalescing / non-native fallback,
// and Pass 3 cache-flush chunk barriers (and cpu_cache_dispatch fallback).
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define WIMG_CHUNK_PAGES        128U
#define WIMG_CACHE_CHUNK_PAGES  64U
#define WIMG_FULL_TLBI_PAGES    256U
#define WIMG_PREFETCH_DISTANCE  8U
#define HOST_PAGE_SIZE          4096ULL

#define WIMG_DEFAULT            0x0U
#define WIMG_USE_DEFAULT        0x80U
#define WIMG_WCOMB              0x6U

enum {
	PURGE_NONVOLATILE = 0,
	PURGE_VOLATILE = 1,
	PURGE_EMPTY = 2,
	PURGE_DENY = 3,
};

struct page_item {
	uint32_t pn;
	bool fictitious;
	bool valid;
};

struct chunk_log {
	unsigned calls;
	unsigned total_pages;
	unsigned max_chunk;
	unsigned last_attr;
	uint32_t first_pn;
	uint32_t last_pn;
};

static void
flush_chunk(const uint32_t *chunk, unsigned count, unsigned attr, struct chunk_log *log)
{
	if (log->total_pages == 0) {
		log->first_pn = chunk[0];
	}
	log->last_pn = chunk[count - 1];
	log->calls++;
	log->total_pages += count;
	if (count > log->max_chunk) {
		log->max_chunk = count;
	}
	log->last_attr = attr;
}

static void
dispatch_non_upl(const struct page_item *items, unsigned n, unsigned attr, struct chunk_log *log)
{
	if (attr & WIMG_USE_DEFAULT) {
		attr = WIMG_DEFAULT;
	}
	uint32_t chunk[WIMG_CHUNK_PAGES];
	unsigned count = 0;

	for (unsigned i = 0; i < n; i++) {
		if (items[i].fictitious || !items[i].valid) {
			continue;
		}
		chunk[count++] = items[i].pn;
		if (count == WIMG_CHUNK_PAGES) {
			flush_chunk(chunk, count, attr, log);
			count = 0;
		}
	}
	if (count > 0) {
		flush_chunk(chunk, count, attr, log);
	}
}

struct tlb_log {
	unsigned full_flushes;
	unsigned range_flushes;
	unsigned per_page_flushes;
	uint64_t range_pages;
};

static uint64_t
fake_phystokv(uint64_t pa)
{
	/* Split aperture at 1 GiB to test run splitting across non-contiguous KVA. */
	if (pa < 0x40000000ULL) {
		return 0xfffffe0000000000ULL + pa;
	}
	return 0xffffff0000000000ULL + pa;
}

static void
run_pass2_tlbi(const uint32_t *pns, unsigned page_cnt, unsigned tlb_flush_pages,
    bool pte_physmap, bool pvh_needed, bool non_native_needed, struct tlb_log *log)
{
	if (!non_native_needed && tlb_flush_pages > WIMG_FULL_TLBI_PAGES) {
		log->full_flushes++;
		return;
	}
	if (pte_physmap && !pvh_needed) {
		unsigned i = 0;
		while (i < page_cnt) {
			uint64_t start_pa = (uint64_t)pns[i] * HOST_PAGE_SIZE;
			uint64_t run_kva = fake_phystokv(start_pa);
			uint64_t run_end_pa = start_pa + HOST_PAGE_SIZE;
			uint64_t run_len = HOST_PAGE_SIZE;
			i++;
			while (i < page_cnt) {
				uint64_t next_pa = (uint64_t)pns[i] * HOST_PAGE_SIZE;
				if (next_pa != run_end_pa || fake_phystokv(next_pa) != run_kva + run_len) {
					break;
				}
				run_end_pa += HOST_PAGE_SIZE;
				run_len += HOST_PAGE_SIZE;
				i++;
			}
			log->range_flushes++;
			log->range_pages += run_len / HOST_PAGE_SIZE;
		}
		return;
	}
	for (unsigned i = 0; i < page_cnt; i++) {
		log->per_page_flushes++;
	}
}

struct cache_log {
	unsigned dmb_count;
	unsigned dsb_count;
	unsigned pages_flushed;
	unsigned fallback_calls;
	int preempt_depth;
};

static void
run_pass3_cache(unsigned page_cnt, bool has_cache_dispatch, struct cache_log *log)
{
	unsigned i = 0;

	while (i < page_cnt) {
		log->preempt_depth++;
		assert(log->preempt_depth > 0);
		if (has_cache_dispatch) {
			log->preempt_depth--;
			assert(log->preempt_depth == 0);
			log->fallback_calls++;
			log->dmb_count++;
			log->dsb_count++;
			log->pages_flushed++;
			i++;
			continue;
		}
		unsigned end = i + WIMG_CACHE_CHUNK_PAGES;
		if (end > page_cnt) {
			end = page_cnt;
		}
		log->dmb_count++;
		while (i < end) {
			log->pages_flushed++;
			i++;
		}
		log->dsb_count++;
		log->preempt_depth--;
		assert(log->preempt_depth == 0);
	}
}

static void
test_non_upl_chunking(void)
{
	const unsigned cases[] = { 0, 1, 127, 128, 129, 256, 300 };
	struct page_item items[320];

	for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		unsigned n = cases[c];
		for (unsigned i = 0; i < n; i++) {
			items[i] = (struct page_item){ .pn = i + 10, .fictitious = false, .valid = true };
		}
		struct chunk_log log = { 0 };
		dispatch_non_upl(items, n, WIMG_USE_DEFAULT, &log);
		unsigned expected_calls = (n + WIMG_CHUNK_PAGES - 1) / WIMG_CHUNK_PAGES;
		assert(log.calls == expected_calls);
		assert(log.total_pages == n);
		assert(log.max_chunk <= WIMG_CHUNK_PAGES);
		if (n > 0) {
			assert(log.last_attr == WIMG_DEFAULT);
			assert(log.first_pn == 10 && log.last_pn == 10 + n - 1);
		}
	}

	items[0] = (struct page_item){ .pn = 1, .fictitious = true, .valid = true };
	items[1] = (struct page_item){ .pn = 2, .fictitious = false, .valid = false };
	items[2] = (struct page_item){ .pn = 3, .fictitious = false, .valid = true };
	struct chunk_log log = { 0 };
	dispatch_non_upl(items, 3, WIMG_WCOMB, &log);
	assert(log.calls == 1 && log.total_pages == 1 && log.last_attr == WIMG_WCOMB);
	assert(log.first_pn == 3 && log.last_pn == 3);
}

static void
test_pass2_tlbi(void)
{
	uint32_t pns[260];
	for (unsigned i = 0; i < 260; i++) {
		pns[i] = 100 + i;
	}
	/* On !__ARM_PTE_PHYSMAP__ with native user mappings (e.g. IOSurfaceLock), >256 changed mapped pages takes one full TLBI. */
	struct tlb_log l_native_user = { 0 };
	run_pass2_tlbi(pns, 257, 257, false, true, false, &l_native_user);
	assert(l_native_user.full_flushes == 1 && l_native_user.range_flushes == 0 && l_native_user.per_page_flushes == 0);

	/* Large batch (>256 total pages) with few changed mapped pages (<=256) must NOT issue a system-wide full TLBI. */
	struct tlb_log l_few_changed = { 0 };
	run_pass2_tlbi(pns, 257, 8, false, true, false, &l_few_changed);
	assert(l_few_changed.full_flushes == 0 && l_few_changed.per_page_flushes == 257);

	/* Non-native pt_ops mappings (stage-2 guest pmap) must fall back to per-page pvh walks. */
	struct tlb_log l_non_native = { 0 };
	run_pass2_tlbi(pns, 257, 257, false, true, true, &l_non_native);
	assert(l_non_native.full_flushes == 0 && l_non_native.range_flushes == 0 && l_non_native.per_page_flushes == 257);

	/* With __ARM_PTE_PHYSMAP__ and <=256 physmap-only pages, coalesce contiguous PA+KVA runs. */
	struct tlb_log l_coalesce = { 0 };
	run_pass2_tlbi(pns, 256, 256, true, false, false, &l_coalesce);
	assert(l_coalesce.full_flushes == 0 && l_coalesce.range_flushes == 1 && l_coalesce.range_pages == 256);

	/* On !__ARM_PTE_PHYSMAP__ with <=256 pages, fall back to per-page walk. */
	struct tlb_log l_small = { 0 };
	run_pass2_tlbi(pns, 256, 256, false, false, false, &l_small);
	assert(l_small.full_flushes == 0 && l_small.range_flushes == 0 && l_small.per_page_flushes == 256);

	/* Gap in PA and aperture jump at 1 GiB (page 0x40000) must split runs. */
	const uint32_t split_pns[] = { 10, 11, 13, 0x3fffe, 0x3ffff, 0x40000, 0x40001 };
	struct tlb_log l_split = { 0 };
	run_pass2_tlbi(split_pns, 7, 7, true, false, false, &l_split);
	assert(l_split.range_flushes == 4 && l_split.range_pages == 7);
}

static void
test_pass3_cache_chunks(void)
{
	struct cache_log l1 = { 0 };
	run_pass3_cache(16384, false, &l1);
	assert(l1.dmb_count == 256 && l1.dsb_count == 256);
	assert(l1.pages_flushed == 16384 && l1.fallback_calls == 0 && l1.preempt_depth == 0);

	struct cache_log l2 = { 0 };
	run_pass3_cache(65, false, &l2);
	assert(l2.dmb_count == 2 && l2.dsb_count == 2 && l2.pages_flushed == 65 && l2.preempt_depth == 0);

	struct cache_log l3 = { 0 };
	run_pass3_cache(10, true, &l3);
	assert(l3.fallback_calls == 10 && l3.dmb_count == 10 && l3.dsb_count == 10 && l3.pages_flushed == 10);
}

static void
run_pass1_prefetch(const struct page_item *items, unsigned page_cnt,
    unsigned *prefetched, unsigned *skipped_invalid)
{
	*prefetched = 0;
	*skipped_invalid = 0;
	for (unsigned i = 0; i < page_cnt; i++) {
		if (i + WIMG_PREFETCH_DISTANCE < page_cnt) {
			unsigned pf = i + WIMG_PREFETCH_DISTANCE;
			assert(pf < page_cnt);
			if (items[pf].valid) {
				(*prefetched)++;
			} else {
				(*skipped_invalid)++;
			}
		}
	}
}

struct upl_sim_result {
	bool fast_path_possible;
	bool memq_walk;
	bool fast_path_full_commit;
	bool inactivate;
	unsigned walked;
	int64_t purgeable_delta;
	int64_t purgeable_wired_delta;
	int64_t ledger_volatile_delta;
	int64_t ledger_nonvolatile_delta;
	int64_t ledger_footprint_delta;
};

struct upl_sim_args {
	int purgable;
	bool internal;
	bool lite;
	bool kernel_object;
	bool shadowed;
	bool is_vector;
	bool free_absent;
	uint64_t offset;
	uint64_t u_offset;
	uint64_t paging_offset;
	uint64_t resident_pages;
	uint64_t commit_pages;
	uint64_t object_pages;
	bool has_page_list;
};

static void
run_upl_commit_sim(const struct upl_sim_args *a, struct upl_sim_result *out)
{
	*out = (struct upl_sim_result){ 0 };
	if (a->free_absent || a->is_vector || a->resident_pages == 0) {
		return;
	}
	bool pv = (a->purgable == PURGE_VOLATILE);
	bool pe = (a->purgable == PURGE_EMPTY);
	bool full_internal_lite =
	    a->internal && a->lite && !a->kernel_object && !a->shadowed &&
	    a->offset == 0 && a->u_offset == 0 && a->paging_offset == 0 &&
	    a->commit_pages == a->object_pages;
	if ((pv || pe) && !full_internal_lite) {
		return;
	}
	out->inactivate = pe;
	if (full_internal_lite) {
		out->memq_walk = true;
		if (!pv && !pe && a->resident_pages == a->object_pages) {
			out->fast_path_full_commit = true;
		}
	}
	out->fast_path_possible = true;
	unsigned unwired = 0;
	if (out->memq_walk) {
		for (uint64_t i = 0; i < a->object_pages; i++) {
			if (i >= a->resident_pages) {
				if (!a->has_page_list) {
					break;
				}
				continue;
			}
			out->walked++;
			unwired++;
		}
	}
	if (unwired > 0) {
		if (pv) {
			out->purgeable_delta += (int64_t)unwired;
			out->purgeable_wired_delta -= (int64_t)unwired;
		}
		if (a->internal && (pv || pe)) {
			int64_t bytes = (int64_t)((uint64_t)unwired * HOST_PAGE_SIZE);
			out->ledger_volatile_delta += bytes;
			out->ledger_nonvolatile_delta -= bytes;
			out->ledger_footprint_delta -= bytes;
		}
	}
}

static void
test_pass1_prefetch(void)
{
	struct page_item items[16];
	for (unsigned i = 0; i < 16; i++) {
		items[i] = (struct page_item){ .pn = i + 1, .fictitious = false, .valid = (i != 10 && i != 14) };
	}
	unsigned prefetched = 0, skipped = 0;
	run_pass1_prefetch(items, 16, &prefetched, &skipped);
	assert(prefetched == 6 && skipped == 2);

	run_pass1_prefetch(items, 8, &prefetched, &skipped);
	assert(prefetched == 0 && skipped == 0);
}

static void
test_upl_purgeable_fast_path(void)
{
	struct upl_sim_result r;
	const struct upl_sim_args base = {
		.purgable = PURGE_VOLATILE,
		.internal = true,
		.lite = true,
		.resident_pages = 16,
		.commit_pages = 16,
		.object_pages = 16,
	};

	/* VOLATILE full internal UPL_LITE: memq walk, no full_commit shortcut, exact counter+ledger deltas. */
	run_upl_commit_sim(&base, &r);
	assert(r.fast_path_possible && r.memq_walk && !r.fast_path_full_commit && !r.inactivate);
	assert(r.walked == 16 && r.purgeable_delta == 16 && r.purgeable_wired_delta == -16);
	assert(r.ledger_volatile_delta == (int64_t)(16 * HOST_PAGE_SIZE));
	assert(r.ledger_nonvolatile_delta == -(int64_t)(16 * HOST_PAGE_SIZE));
	assert(r.ledger_footprint_delta == -(int64_t)(16 * HOST_PAGE_SIZE));

	/* EMPTY sparse internal UPL_LITE: early break at resident_pages, inactivate, ledger delta, no purgeable_count change. */
	struct upl_sim_args a = base;
	a.purgable = PURGE_EMPTY;
	a.resident_pages = 5;
	run_upl_commit_sim(&a, &r);
	assert(r.fast_path_possible && r.memq_walk && !r.fast_path_full_commit && r.inactivate);
	assert(r.walked == 5 && r.purgeable_delta == 0 && r.purgeable_wired_delta == 0);
	assert(r.ledger_volatile_delta == (int64_t)(5 * HOST_PAGE_SIZE));
	assert(r.ledger_nonvolatile_delta == -(int64_t)(5 * HOST_PAGE_SIZE));
	assert(r.ledger_footprint_delta == -(int64_t)(5 * HOST_PAGE_SIZE));

	/* NONVOLATILE full internal UPL_LITE keeps fast_path_full_commit. */
	a = base;
	a.purgable = PURGE_NONVOLATILE;
	run_upl_commit_sim(&a, &r);
	assert(r.fast_path_possible && r.memq_walk && r.fast_path_full_commit && !r.inactivate);
	assert(r.walked == 16 && r.ledger_volatile_delta == 0 && r.purgeable_delta == 0);

	/* NONVOLATILE sparse internal UPL_LITE disables fast_path_full_commit. */
	a.resident_pages = 8;
	run_upl_commit_sim(&a, &r);
	assert(r.fast_path_possible && r.memq_walk && !r.fast_path_full_commit && r.walked == 8);

	/* Every full_internal_lite exclusion must block VOLATILE/EMPTY from fast_path_possible. */
	a = base; a.shadowed = true; run_upl_commit_sim(&a, &r); assert(!r.fast_path_possible);
	a = base; a.lite = false; a.purgable = PURGE_EMPTY; run_upl_commit_sim(&a, &r); assert(!r.fast_path_possible);
	a = base; a.kernel_object = true; run_upl_commit_sim(&a, &r); assert(!r.fast_path_possible);
	a = base; a.offset = HOST_PAGE_SIZE; run_upl_commit_sim(&a, &r); assert(!r.fast_path_possible);
	a = base; a.u_offset = HOST_PAGE_SIZE; run_upl_commit_sim(&a, &r); assert(!r.fast_path_possible);
	a = base; a.paging_offset = HOST_PAGE_SIZE; run_upl_commit_sim(&a, &r); assert(!r.fast_path_possible);
	a = base; a.commit_pages = 8; run_upl_commit_sim(&a, &r); assert(!r.fast_path_possible);
	a = base; a.free_absent = true; run_upl_commit_sim(&a, &r); assert(!r.fast_path_possible);
	a = base; a.is_vector = true; run_upl_commit_sim(&a, &r); assert(!r.fast_path_possible);

	/* Shadowed non-purgeable UPL retains upstream fast_path_possible without memq_walk. */
	a = base; a.purgable = PURGE_NONVOLATILE; a.shadowed = true;
	run_upl_commit_sim(&a, &r);
	assert(r.fast_path_possible && !r.memq_walk && !r.fast_path_full_commit);
}

struct bidir_page {
	struct bidir_page *next;
	struct bidir_page *prev;
	struct bidir_page *pq_next;
	struct bidir_page *pq_prev;
	uint64_t offset;
	uint16_t wire_count;
	uint8_t q_state;
	bool absent;
	bool busy;
	bool reference;
	bool no_cache;
	bool pmapped;
	bool hw_referenced;
	unsigned wakeups;
	unsigned traversals;
	unsigned processed;
};

enum {
	Q_NOT_ON_Q = 0,
	Q_ACTIVE = 1,
	Q_INACTIVE_INTERNAL = 2,
	Q_THROTTLED = 3,
	Q_COMPRESSOR = 4,
	Q_WIRED = 5,
	Q_IOPL_WIRED = 6,
};

struct bidir_state {
	struct bidir_page *first_local;
	struct bidir_page *last_local;
	int unwired_count;
	int local_queue_count;
	uint32_t cleared_bits;
	bool full_commit;
	unsigned wakeups;
	uint64_t bitmap[8]; /* up to 512 pages */
};

static bool
bmap_test(const uint64_t *bm, unsigned idx)
{
	return ((bm[idx >> 6] >> (idx & 63U)) & 1ULL) != 0;
}

static void
bmap_clear(uint64_t *bm, unsigned idx)
{
	bm[idx >> 6] &= ~(1ULL << (idx & 63U));
}

static void
bmap_set(uint64_t *bm, unsigned idx)
{
	bm[idx >> 6] |= (1ULL << (idx & 63U));
}

static void
bidir_process_one(
	struct bidir_state *st,
	struct bidir_page *m,
	uint32_t commit_pages,
	uint8_t target_q_state,
	bool inactivate)
{
	m->traversals++;
	unsigned pg_num = (unsigned)(m->offset / HOST_PAGE_SIZE);
	if (pg_num >= commit_pages || !bmap_test(st->bitmap, pg_num)) {
		return;
	}
	bmap_clear(st->bitmap, pg_num);
	st->cleared_bits++;
	m->processed++;

	if (m->q_state == Q_COMPRESSOR) {
		assert(m->busy);
		m->busy = false;
		m->wakeups++;
		st->wakeups++;
		return;
	}
	if (m->absent) {
		assert(m->q_state == Q_NOT_ON_Q && m->wire_count == 0 && m->busy);
		m->absent = false;
		m->busy = false;
		m->wakeups++;
		st->wakeups++;
	} else {
		assert(m->wire_count > 0);
		assert(m->q_state == Q_WIRED || m->q_state == Q_IOPL_WIRED);
		m->wire_count--;
		if (m->wire_count != 0) {
			return;
		}
		m->q_state = Q_NOT_ON_Q;
		st->unwired_count++;
	}

	assert(m->pq_next == NULL && m->pq_prev == NULL);
	if (st->last_local == NULL) {
		assert(st->first_local == NULL);
		st->last_local = m;
		st->first_local = m;
	} else {
		m->pq_next = st->first_local;
		st->first_local->pq_prev = m;
		st->first_local = m;
	}
	if (inactivate) {
		m->reference = false;
		m->no_cache = false;
		if (m->pmapped) {
			m->hw_referenced = false;
		}
	}
	st->local_queue_count++;
	m->q_state = target_q_state;
}

/* Independent reference oracle (does not share implementation with bidir_process_one). */
static void
reference_commit_range(
	struct bidir_state *sr,
	struct bidir_page *sentinel,
	uint32_t commit_pages,
	uint32_t upl_pages,
	uint8_t target_q_state,
	bool inactivate)
{
	assert(commit_pages <= upl_pages);
	for (struct bidir_page *cur = sentinel->next; cur != sentinel; cur = cur->next) {
		cur->traversals++;
		uint64_t pg = cur->offset / HOST_PAGE_SIZE;
		if (pg >= commit_pages) {
			continue;
		}
		if (!((sr->bitmap[pg >> 6] >> (pg & 63U)) & 1ULL)) {
			continue;
		}
		sr->bitmap[pg >> 6] &= ~(1ULL << (pg & 63U));
		sr->cleared_bits++;
		cur->processed++;

		if (cur->q_state == Q_COMPRESSOR) {
			assert(cur->busy);
			cur->busy = false;
			cur->wakeups++;
			sr->wakeups++;
			continue;
		}
		if (cur->absent) {
			assert(cur->q_state == Q_NOT_ON_Q && cur->wire_count == 0 && cur->busy);
			cur->absent = false;
			cur->busy = false;
			cur->wakeups++;
			sr->wakeups++;
		} else {
			assert(cur->wire_count > 0 && (cur->q_state == Q_WIRED || cur->q_state == Q_IOPL_WIRED));
			cur->wire_count--;
			if (cur->wire_count > 0) {
				continue;
			}
			cur->q_state = Q_NOT_ON_Q;
			sr->unwired_count++;
		}
		if (inactivate) {
			cur->reference = false;
			cur->no_cache = false;
			if (cur->pmapped) {
				cur->hw_referenced = false;
			}
		}
		assert(cur->pq_next == NULL && cur->pq_prev == NULL);
		if (sr->first_local == NULL) {
			sr->first_local = cur;
			sr->last_local = cur;
		} else {
			cur->pq_next = sr->first_local;
			sr->first_local->pq_prev = cur;
			sr->first_local = cur;
		}
		sr->local_queue_count++;
		cur->q_state = target_q_state;
	}
	sr->full_commit = (sr->cleared_bits == upl_pages);
}

static void
test_upl_bidir_fast_path(void)
{
	const unsigned sizes[] = { 0, 1, 2, 3, 4, 5, 6, 7, 63, 64, 65, 127, 128, 129, 257 };
	const uint8_t targets[] = { Q_ACTIVE, Q_INACTIVE_INTERNAL, Q_THROTTLED };

	for (unsigned si = 0; si < sizeof(sizes) / sizeof(sizes[0]); si++) {
		unsigned n = sizes[si];
		for (unsigned ti = 0; ti < sizeof(targets) / sizeof(targets[0]); ti++) {
			uint8_t target_q = targets[ti];
			for (int mode = 0; mode < 4; mode++) {
				/* mode 0: full commit, mode 1: partial bitmap/range, mode 2: all bitmap clear, mode 3: shuffled offsets + out-of-range */
				struct bidir_page sf_head = { 0 }, sr_head = { 0 };
				struct bidir_page pf[257], pr[257];
				memset(pf, 0, sizeof(pf));
				memset(pr, 0, sizeof(pr));
				sf_head.next = sf_head.prev = &sf_head;
				sr_head.next = sr_head.prev = &sr_head;
				struct bidir_state sf = { 0 }, sr = { 0 };
				uint32_t upl_pages = (mode == 3) ? (n + 4U) : (n > 0 ? n : 1U);
				uint32_t commit_pages = (mode == 1 && n > 1) ? (n - 1U) : (mode == 3 && n > 2) ? n : upl_pages;

				for (unsigned i = 0; i < n; i++) {
					unsigned off_idx = i;
					if (mode == 3) {
						off_idx = n - 1U - i; /* reversed order bijection for every n */
						if (i == n - 1U && n > 2U) {
							off_idx = n + 2U; /* resident page outside commit_pages */
						}
					}
					pf[i].offset = (uint64_t)off_idx * HOST_PAGE_SIZE;
					pf[i].reference = true;
					pf[i].no_cache = true;
					pf[i].pmapped = (i % 3 == 0);
					pf[i].hw_referenced = pf[i].pmapped;
					if (i % 13 == 1 && n >= 5) {
						pf[i].wire_count = (i % 26 == 1) ? 3 : 2;
						pf[i].q_state = (i & 1) ? Q_IOPL_WIRED : Q_WIRED;
					} else if (i % 17 == 2 && n >= 5) {
						pf[i].absent = true;
						pf[i].busy = true;
						pf[i].q_state = Q_NOT_ON_Q;
					} else if (i % 19 == 3 && n >= 5) {
						pf[i].q_state = Q_COMPRESSOR;
						pf[i].busy = true;
					} else {
						pf[i].wire_count = 1;
						pf[i].q_state = (i & 1) ? Q_IOPL_WIRED : Q_WIRED;
					}
					if (mode == 0 || (mode == 1 && i % 11 != 5) || (mode == 3 && off_idx < commit_pages)) {
						bmap_set(sf.bitmap, off_idx);
					}
					/* Link into circular sentinel queue */
					pf[i].next = &sf_head;
					pf[i].prev = sf_head.prev;
					sf_head.prev->next = &pf[i];
					sf_head.prev = &pf[i];

					pr[i] = pf[i];
					pr[i].next = &sr_head;
					pr[i].prev = sr_head.prev;
					sr_head.prev->next = &pr[i];
					sr_head.prev = &pr[i];
				}
				memcpy(sr.bitmap, sf.bitmap, sizeof(sf.bitmap));

				bool inactivate = (target_q == Q_INACTIVE_INTERNAL) || (target_q == Q_THROTTLED && (mode & 1));
				if (n > 0) {
					/* Bidirectional 2x MLP walk on circular sentinel queue */
					struct bidir_page *fwd = sf_head.next;
					struct bidir_page *bwd = sf_head.prev;
					while (fwd != &sf_head) {
						bool single = (fwd == bwd);
						struct bidir_page *nf = fwd->next;
						struct bidir_page *nb = single ? NULL : bwd->prev;
						bidir_process_one(&sf, fwd, commit_pages, target_q, inactivate);
						if (!single) {
							bidir_process_one(&sf, bwd, commit_pages, target_q, inactivate);
						}
						if (single || nf == bwd || nf == &sf_head || nb == &sf_head) {
							break;
						}
						fwd = nf;
						bwd = nb;
					}
				}
				sf.full_commit = (sf.cleared_bits == upl_pages);

				reference_commit_range(&sr, &sr_head, commit_pages, upl_pages, target_q, inactivate);

				assert(sf.unwired_count == sr.unwired_count);
				assert(sf.local_queue_count == sr.local_queue_count);
				assert(sf.cleared_bits == sr.cleared_bits);
				assert(sf.full_commit == sr.full_commit);
				assert(sf.wakeups == sr.wakeups);
				assert(memcmp(sf.bitmap, sr.bitmap, sizeof(sf.bitmap)) == 0);
				for (unsigned i = 0; i < n; i++) {
					assert(pf[i].traversals == 1 && pr[i].traversals == 1);
					assert(pf[i].processed == pr[i].processed);
					assert(pf[i].wire_count == pr[i].wire_count);
					assert(pf[i].q_state == pr[i].q_state);
					assert(pf[i].absent == pr[i].absent);
					assert(pf[i].busy == pr[i].busy);
					assert(pf[i].reference == pr[i].reference);
					assert(pf[i].no_cache == pr[i].no_cache);
					assert(pf[i].hw_referenced == pr[i].hw_referenced);
					assert(pf[i].wakeups == pr[i].wakeups);
					if (pf[i].processed && inactivate && pf[i].q_state == target_q) {
						assert(!pf[i].reference && !pf[i].no_cache && !pf[i].hw_referenced);
					}
				}
				int walked_q = 0;
				for (struct bidir_page *q = sf.first_local; q != NULL; q = q->pq_next) {
					walked_q++;
					if (q->pq_next == NULL) {
						assert(q == sf.last_local);
					} else {
						assert(q->pq_next->pq_prev == q);
					}
				}
				assert(walked_q == sf.local_queue_count);
			}
		}
	}
}

int
main(void)
{
	test_non_upl_chunking();
	test_pass1_prefetch();
	test_pass2_tlbi();
	test_pass3_cache_chunks();
	test_upl_purgeable_fast_path();
	test_upl_bidir_fast_path();
	return 0;
}
