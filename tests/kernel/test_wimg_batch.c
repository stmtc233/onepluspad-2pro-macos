// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host check for the batching rules in vm-batch-wimg-tlb-and-cache-maintenance.patch:
// non-UPL chunking, Pass 2 native full-TLBI cutoff / coalescing / non-native fallback,
// and Pass 3 cache-flush chunk barriers (and cpu_cache_dispatch fallback).
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#define WIMG_CHUNK_PAGES        128U
#define WIMG_CACHE_CHUNK_PAGES  64U
#define WIMG_FULL_TLBI_PAGES    256U
#define HOST_PAGE_SIZE          4096ULL

#define WIMG_DEFAULT            0x0U
#define WIMG_USE_DEFAULT        0x80U
#define WIMG_WCOMB              0x6U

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
run_pass2_tlbi(const uint32_t *pns, unsigned page_cnt, bool pte_physmap,
    bool pvh_needed, bool non_native_needed, struct tlb_log *log)
{
	if (!non_native_needed && page_cnt > WIMG_FULL_TLBI_PAGES) {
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
		if (has_cache_dispatch) {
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
		log->preempt_depth++;
		log->dmb_count++;
		while (i < end) {
			log->pages_flushed++;
			i++;
		}
		log->dsb_count++;
		log->preempt_depth--;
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
	/* On !__ARM_PTE_PHYSMAP__ with native user mappings (e.g. IOSurfaceLock), >256 pages takes one full TLBI. */
	struct tlb_log l_native_user = { 0 };
	run_pass2_tlbi(pns, 257, false, true, false, &l_native_user);
	assert(l_native_user.full_flushes == 1 && l_native_user.range_flushes == 0 && l_native_user.per_page_flushes == 0);

	/* Non-native pt_ops mappings (stage-2 guest pmap) must fall back to per-page pvh walks. */
	struct tlb_log l_non_native = { 0 };
	run_pass2_tlbi(pns, 257, false, true, true, &l_non_native);
	assert(l_non_native.full_flushes == 0 && l_non_native.range_flushes == 0 && l_non_native.per_page_flushes == 257);

	/* With __ARM_PTE_PHYSMAP__ and <=256 physmap-only pages, coalesce contiguous PA+KVA runs. */
	struct tlb_log l_coalesce = { 0 };
	run_pass2_tlbi(pns, 256, true, false, false, &l_coalesce);
	assert(l_coalesce.full_flushes == 0 && l_coalesce.range_flushes == 1 && l_coalesce.range_pages == 256);

	/* On !__ARM_PTE_PHYSMAP__ with <=256 pages, fall back to per-page walk. */
	struct tlb_log l_small = { 0 };
	run_pass2_tlbi(pns, 256, false, false, false, &l_small);
	assert(l_small.full_flushes == 0 && l_small.range_flushes == 0 && l_small.per_page_flushes == 256);

	/* Gap in PA and aperture jump at 1 GiB (page 0x40000) must split runs. */
	const uint32_t split_pns[] = { 10, 11, 13, 0x3fffe, 0x3ffff, 0x40000, 0x40001 };
	struct tlb_log l_split = { 0 };
	run_pass2_tlbi(split_pns, 7, true, false, false, &l_split);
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

int
main(void)
{
	test_non_upl_chunking();
	test_pass2_tlbi();
	test_pass3_cache_chunks();
	return 0;
}
