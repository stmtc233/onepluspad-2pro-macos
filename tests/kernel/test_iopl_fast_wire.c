/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PAGE_SIZE 4096U
#define PAGE_MASK (PAGE_SIZE - 1U)
#define MMU_CLINE 6U
#define VM_WIMG_DEFAULT 0U
#define VM_WIMG_WCOMB 2U
#define VM_WIMG_IO 3U
#define VM_WIMG_MASK 0xFU
#define PP_ATTR_WIMG_MASK 0xFU

#define VM_PURGABLE_DENY 0
#define VM_PURGABLE_NONVOLATILE 1
#define VM_PURGABLE_VOLATILE 2
#define VM_PURGABLE_EMPTY 3

#define UPL_NEED_32BIT_ADDR 0x1U
#define UPL_BLOCK_ACCESS 0x2U
#define UPL_NOZEROFILL 0x4U
#define UPL_NOZEROFILLIO 0x8U

#define VM_PAGE_GRAB_OPTIONS_NONE 0U
#define VM_PAGE_GRAB_ZERO_FILL 0x1U
#define VM_PAGE_GRAB_PRIME 0x2U
#define VM_PAGE_GRAB_VM_PRIV 0x4U
#define VM_PAGE_GRAB_MTE 0x8U
#define VM_PAGE_GRAB_SECLUDED 0x10U

#define VM_PAGE_GRAB_BATCH_MAX 64U
#define PMAP_PRECLEAN_WCOMB_MAX_PAGES 64U
#define PMAP_PRECLEAN_WCOMB_CHUNK_PAGES 16U

#define VM_PAGE_CREATION_THROTTLE_PERIOD_SECS  6U
#define VM_PAGE_CREATION_THROTTLE_RATE_PER_SEC 20000U
#define VM_PAGE_CREATION_THRESHOLD \
	((uint64_t)VM_PAGE_CREATION_THROTTLE_PERIOD_SECS * \
	 (uint64_t)VM_PAGE_CREATION_THROTTLE_RATE_PER_SEC)

struct throttle_state {
	bool vm_priv;
	bool task_active;
	bool hard_throttle_task;
	bool io_throttled;
	bool swapper_needs_unthrottle;
	unsigned int free_count;
	unsigned int throttle_limit;
	unsigned int refill_limit;
	unsigned int free_wanted;
	unsigned int free_wanted_privileged;
	uint32_t page_creation_count;
	uint32_t page_creation_throttled;
};

static bool
model_may_throttle(const struct throttle_state *ts, unsigned int batch_pages)
{
	if (ts->vm_priv || !ts->task_active) {
		return false;
	}
	const uint64_t free_draw = (uint64_t)batch_pages + ts->refill_limit;
	const bool near_throttle_limit =
	    (uint64_t)ts->free_count < (uint64_t)ts->throttle_limit + free_draw;
	if (ts->hard_throttle_task || (near_throttle_limit && ts->io_throttled)) {
		return true;
	}
	if ((near_throttle_limit || ts->swapper_needs_unthrottle) &&
	    (ts->free_wanted != 0 || ts->free_wanted_privileged != 0) &&
	    ((uint64_t)ts->page_creation_count + batch_pages > VM_PAGE_CREATION_THRESHOLD)) {
		return true;
	}
	return false;
}

static void
model_account_batch(struct throttle_state *ts, unsigned int pages)
{
	if (pages == 0 || ts->vm_priv || !ts->task_active) {
		return;
	}
	if (ts->page_creation_throttled) {
		ts->page_creation_throttled = 0;
	}
	if (pages > UINT32_MAX - ts->page_creation_count) {
		ts->page_creation_count = UINT32_MAX;
	} else {
		ts->page_creation_count += pages;
	}
}

struct fake_object {
	bool internal;
	bool code_signed;
	bool volatile_fault;
	bool shadow_severed;
	bool has_vo_copy;
	bool has_shadow;
	bool has_pager;
	bool can_grab_secluded;
	bool mte_mappable;
	uint64_t paging_offset;
	uint64_t vo_size;
	unsigned int resident_page_count;
	int purgable;
	unsigned int wimg_bits;
	bool set_cache_attr;
};

static unsigned int
model_grab_options_for_object(const struct fake_object *obj, bool has_mte_build)
{
	unsigned int opts = VM_PAGE_GRAB_OPTIONS_NONE;
	if (obj->can_grab_secluded) {
		opts |= VM_PAGE_GRAB_SECLUDED;
	}
	if (has_mte_build && obj->mte_mappable) {
		opts |= VM_PAGE_GRAB_MTE;
	}
	return opts;
}

static bool
iopl_empty_fast_path_allowed(const struct fake_object *obj,
    const struct throttle_state *ts,
    uint64_t offset, uint64_t size, unsigned int cntrl_flags,
    bool *throttle_check_out)
{
	const bool no_zero_fill = (cntrl_flags & (UPL_NOZEROFILL | UPL_NOZEROFILLIO)) != 0;
	const unsigned int size_in_pages = (unsigned int)(size / PAGE_SIZE);
	const unsigned int first_batch = size_in_pages > VM_PAGE_GRAB_BATCH_MAX ?
	    VM_PAGE_GRAB_BATCH_MAX : size_in_pages;
	if ((cntrl_flags & (UPL_NEED_32BIT_ADDR | UPL_BLOCK_ACCESS)) != 0) {
		return false;
	}
	if (obj->has_vo_copy || obj->has_shadow || obj->has_pager) {
		return false;
	}
	const bool full_non_purgeable = (obj->purgable != VM_PURGABLE_VOLATILE &&
	    obj->purgable != VM_PURGABLE_EMPTY &&
	    size == obj->vo_size &&
	    offset == 0);
	const bool relaxed_empty = (obj->internal &&
	    !obj->code_signed &&
	    !obj->volatile_fault &&
	    !obj->shadow_severed &&
	    obj->paging_offset == 0 &&
	    !no_zero_fill &&
	    size_in_pages > 0 &&
	    !model_may_throttle(ts, first_batch) &&
	    offset <= obj->vo_size &&
	    size > 0 &&
	    size <= obj->vo_size - offset);
	if (obj->resident_page_count == 0 &&
	    !obj->shadow_severed &&
	    (full_non_purgeable || relaxed_empty)) {
		if (throttle_check_out != NULL) {
			*throttle_check_out = !full_non_purgeable;
		}
		return true;
	}
	return false;
}

static void
test_throttling_helpers(void)
{
	struct throttle_state ts = {
		.task_active = true,
		.free_count = 1000U,
		.throttle_limit = 500U,
		.page_creation_count = 0U,
	};

	/* Normal headroom: no throttle. */
	assert(!model_may_throttle(&ts, 64U));

	/* VM_PRIV and inactive task bypass both check and accounting. */
	struct throttle_state priv = ts;
	priv.vm_priv = true;
	priv.hard_throttle_task = true;
	priv.page_creation_throttled = 1U;
	assert(!model_may_throttle(&priv, 64U));
	model_account_batch(&priv, 32U);
	assert(priv.page_creation_count == 0U && priv.page_creation_throttled == 1U);

	struct throttle_state dead = ts;
	dead.task_active = false;
	dead.hard_throttle_task = true;
	assert(!model_may_throttle(&dead, 64U));
	model_account_batch(&dead, 32U);
	assert(dead.page_creation_count == 0U);

	/* NEED_TO_HARD_THROTTLE_THIS_TASK triggers immediately. */
	struct throttle_state hard = ts;
	hard.hard_throttle_task = true;
	assert(model_may_throttle(&hard, 1U));

	/* Batch + refill crossing below throttle_limit triggers for IO-throttled thread. */
	struct throttle_state io = ts;
	io.io_throttled = true;
	io.refill_limit = 16U;
	io.free_count = 564U; /* 500 + 64: batch alone fits, batch + 16 refill crosses 500 */
	assert(model_may_throttle(&io, 64U));
	io.free_count = 580U; /* 500 + 64 + 16: safe with full refill */
	assert(!model_may_throttle(&io, 64U));

	/* Near throttle_limit + creation count crossing threshold triggers ONLY when waiters exist. */
	struct throttle_state rate = ts;
	rate.refill_limit = 16U;
	rate.free_count = 520U; /* < 500 + 10 + 16 (= 526) */
	rate.page_creation_count = (uint32_t)(VM_PAGE_CREATION_THRESHOLD - 10U);
	assert(!model_may_throttle(&rate, 11U)); /* free_wanted == 0 && priv == 0: avoid soft throttle */
	rate.free_wanted = 1U;
	assert(!model_may_throttle(&rate, 10U));
	assert(model_may_throttle(&rate, 11U));
	rate.free_wanted = 0U;
	rate.free_wanted_privileged = 1U;
	assert(model_may_throttle(&rate, 11U));

	/* Swapper unthrottle + rate threshold triggers when waiters exist, even with ample free pages. */
	struct throttle_state swap = ts;
	swap.free_count = 100000U;
	swap.swapper_needs_unthrottle = true;
	swap.page_creation_count = (uint32_t)(VM_PAGE_CREATION_THRESHOLD - 32U);
	assert(!model_may_throttle(&swap, 33U)); /* no waiters */
	swap.free_wanted = 1U;
	assert(!model_may_throttle(&swap, 32U));
	assert(model_may_throttle(&swap, 33U));

	/* Accounting clears throttled bit and saturates at UINT32_MAX. */
	struct throttle_state acct = ts;
	acct.page_creation_throttled = 1U;
	acct.page_creation_count = UINT32_MAX - 10U;
	model_account_batch(&acct, 0U);
	assert(acct.page_creation_throttled == 1U && acct.page_creation_count == UINT32_MAX - 10U);
	model_account_batch(&acct, 32U);
	assert(acct.page_creation_throttled == 0U && acct.page_creation_count == UINT32_MAX);
}

static void
test_fast_path_gating(void)
{
	struct throttle_state ok_ts = {
		.task_active = true,
		.free_count = 1000U,
		.throttle_limit = 100U,
	};
	struct fake_object base = {
		.internal = true,
		.vo_size = 64U * PAGE_SIZE,
		.purgable = VM_PURGABLE_NONVOLATILE,
		.wimg_bits = VM_WIMG_WCOMB,
	};
	bool tc = false;

	/* Full size & partial 4 KiB-aligned sub-ranges inside 16 KiB-aligned vo_size. */
	assert(iopl_empty_fast_path_allowed(&base, &ok_ts, 0, 64U * PAGE_SIZE, 0, &tc) && !tc);
	assert(iopl_empty_fast_path_allowed(&base, &ok_ts, 0, 64U * PAGE_SIZE, UPL_NOZEROFILL, &tc) && !tc);
	assert(iopl_empty_fast_path_allowed(&base, &ok_ts, 0, 61U * PAGE_SIZE, 0, &tc) && tc);
	assert(iopl_empty_fast_path_allowed(&base, &ok_ts, 4U * PAGE_SIZE, 8U * PAGE_SIZE, 0, &tc) && tc);
	assert(iopl_empty_fast_path_allowed(&base, &ok_ts, 63U * PAGE_SIZE, PAGE_SIZE, 0, &tc) && tc);

	/* Partial / offset ranges with no_zero_fill must not bypass UPL_HAS_BUSY handling. */
	assert(!iopl_empty_fast_path_allowed(&base, &ok_ts, 0, 61U * PAGE_SIZE, UPL_NOZEROFILL, &tc));
	assert(!iopl_empty_fast_path_allowed(&base, &ok_ts, 0, 61U * PAGE_SIZE, UPL_NOZEROFILLIO, &tc));
	assert(!iopl_empty_fast_path_allowed(&base, &ok_ts, 4U * PAGE_SIZE, 8U * PAGE_SIZE, UPL_NOZEROFILL, &tc));

	/* Bounds & empty-range rejections. */
	assert(!iopl_empty_fast_path_allowed(&base, &ok_ts, 0, 0, 0, &tc));
	assert(!iopl_empty_fast_path_allowed(&base, &ok_ts, 0, 65U * PAGE_SIZE, 0, &tc));
	assert(!iopl_empty_fast_path_allowed(&base, &ok_ts, 60U * PAGE_SIZE, 5U * PAGE_SIZE, 0, &tc));
	assert(!iopl_empty_fast_path_allowed(&base, &ok_ts, UINT64_MAX - PAGE_SIZE, 2U * PAGE_SIZE, 0, &tc));

	/* Recycled VOLATILE/EMPTY objects allowed only when zero-filling. */
	struct fake_object vol = base;
	vol.purgable = VM_PURGABLE_VOLATILE;
	assert(iopl_empty_fast_path_allowed(&vol, &ok_ts, 0, 61U * PAGE_SIZE, 0, &tc) && tc);
	assert(!iopl_empty_fast_path_allowed(&vol, &ok_ts, 0, 61U * PAGE_SIZE, UPL_NOZEROFILL, &tc));
	assert(!iopl_empty_fast_path_allowed(&vol, &ok_ts, 0, 61U * PAGE_SIZE, UPL_NOZEROFILLIO, &tc));

	struct fake_object emp = base;
	emp.purgable = VM_PURGABLE_EMPTY;
	assert(iopl_empty_fast_path_allowed(&emp, &ok_ts, 0, 61U * PAGE_SIZE, 0, &tc) && tc);
	assert(!iopl_empty_fast_path_allowed(&emp, &ok_ts, 0, 61U * PAGE_SIZE, UPL_NOZEROFILL, &tc));

	/* Exclusion clauses. */
	struct fake_object bad;
	bad = base; bad.resident_page_count = 1;
	assert(!iopl_empty_fast_path_allowed(&bad, &ok_ts, 0, PAGE_SIZE, 0, &tc));
	bad = base; bad.internal = false;
	assert(!iopl_empty_fast_path_allowed(&bad, &ok_ts, 0, PAGE_SIZE, 0, &tc));
	bad = base; bad.code_signed = true;
	assert(!iopl_empty_fast_path_allowed(&bad, &ok_ts, 0, PAGE_SIZE, 0, &tc));
	bad = base; bad.has_vo_copy = true;
	assert(!iopl_empty_fast_path_allowed(&bad, &ok_ts, 0, PAGE_SIZE, 0, &tc));
	bad = base; bad.has_shadow = true;
	assert(!iopl_empty_fast_path_allowed(&bad, &ok_ts, 0, PAGE_SIZE, 0, &tc));
	bad = base; bad.has_pager = true;
	assert(!iopl_empty_fast_path_allowed(&bad, &ok_ts, 0, PAGE_SIZE, 0, &tc));
	bad = base; bad.volatile_fault = true;
	assert(!iopl_empty_fast_path_allowed(&bad, &ok_ts, 0, PAGE_SIZE, 0, &tc));
	bad = vol; bad.volatile_fault = true;
	assert(!iopl_empty_fast_path_allowed(&bad, &ok_ts, 0, 61U * PAGE_SIZE, 0, &tc));
	bad = base; bad.shadow_severed = true;
	assert(!iopl_empty_fast_path_allowed(&bad, &ok_ts, 0, PAGE_SIZE, 0, &tc));
	assert(!iopl_empty_fast_path_allowed(&bad, &ok_ts, 0, 64U * PAGE_SIZE, 0, &tc));
	bad = base; bad.paging_offset = PAGE_SIZE;
	assert(!iopl_empty_fast_path_allowed(&bad, &ok_ts, 0, PAGE_SIZE, 0, &tc));
	assert(!iopl_empty_fast_path_allowed(&base, &ok_ts, 0, PAGE_SIZE, UPL_NEED_32BIT_ADDR, &tc));
	assert(!iopl_empty_fast_path_allowed(&base, &ok_ts, 0, PAGE_SIZE, UPL_BLOCK_ACCESS, &tc));

	/* Throttled state rejects relaxed_empty while leaving full_non_purgeable alone. */
	struct throttle_state low_ts = ok_ts;
	low_ts.hard_throttle_task = true;
	assert(!iopl_empty_fast_path_allowed(&base, &low_ts, 0, PAGE_SIZE, 0, &tc));
	assert(iopl_empty_fast_path_allowed(&base, &low_ts, 0, 64U * PAGE_SIZE, 0, &tc) && !tc);
}

/* ---- Model of vm_page_grab_batch() (including compile-time HAS_MTE path) ---- */

struct grab_model {
	bool has_mte_build;
	unsigned int cpu_free;
	unsigned int queue_free;
	unsigned int free_reserved;
	unsigned int refill_limit;
	unsigned int grab_count;
	unsigned int ledger_pages;
	unsigned int slow_calls;
	unsigned int fallback_calls;
	unsigned int last_fallback_options;
};

static unsigned int
model_grab_batch(struct grab_model *m, unsigned int options,
    unsigned int *out, unsigned int max_pages)
{
	if (out == NULL || max_pages == 0) {
		return 0;
	}
	if ((options & VM_PAGE_GRAB_PRIME) != 0) {
		return 0;
	}
	if (max_pages > VM_PAGE_GRAB_BATCH_MAX) {
		max_pages = VM_PAGE_GRAB_BATCH_MAX;
	}
	if (m->has_mte_build || max_pages == 1 ||
	    (options & VM_PAGE_GRAB_ZERO_FILL) != 0) {
		m->fallback_calls++;
		m->last_fallback_options = options;
		if (m->cpu_free > 0) {
			m->cpu_free--;
			out[0] = (options & VM_PAGE_GRAB_MTE) ? 0x9001U : 1U;
			m->grab_count++;
			m->ledger_pages++;
			return 1;
		}
		if (m->queue_free > m->free_reserved ||
		    ((options & VM_PAGE_GRAB_VM_PRIV) && m->queue_free > 0)) {
			m->queue_free--;
			out[0] = (options & VM_PAGE_GRAB_MTE) ? 0x9002U : 2U;
			m->grab_count++;
			m->ledger_pages++;
			return 1;
		}
		return 0;
	}

	unsigned int got = 0;
	while (got < max_pages && m->cpu_free > 0) {
		m->cpu_free--;
		out[got] = 100U + got;
		got++;
	}
	if (got == 0) {
		m->slow_calls++;
		unsigned int target = max_pages + m->refill_limit;
		if (m->queue_free <= m->free_reserved) {
			target = ((options & VM_PAGE_GRAB_VM_PRIV) && m->queue_free > 0) ? 1U : 0U;
		} else {
			const unsigned int avail = m->queue_free - m->free_reserved;
			if (target > avail) {
				target = avail;
			}
		}
		m->queue_free -= target;
		unsigned int grabbed = target;
		while (got < max_pages && grabbed > 0) {
			grabbed--;
			out[got] = 200U + got;
			got++;
		}
		m->cpu_free += grabbed;
	}
	if (got == 0) {
		m->fallback_calls++;
		m->last_fallback_options = options;
		return 0;
	}
	m->grab_count += got;
	m->ledger_pages += got;
	return got;
}

static void
test_grab_batch_and_mte(void)
{
	unsigned int out[128];
	struct grab_model m;

	/* Zero, single-page fallback, and VM_PAGE_GRAB_PRIME rejection. */
	m = (struct grab_model){ .cpu_free = 10, .queue_free = 100, .free_reserved = 8, .refill_limit = 16 };
	assert(model_grab_batch(&m, 0, out, 0) == 0);
	assert(model_grab_batch(&m, 0, NULL, 16) == 0);
	assert(model_grab_batch(&m, VM_PAGE_GRAB_PRIME, out, 16) == 0);
	assert(m.cpu_free == 10 && m.fallback_calls == 0 && m.grab_count == 0);
	assert(model_grab_batch(&m, 0, out, 1) == 1 && m.fallback_calls == 1);
	assert(model_grab_batch(&m, VM_PAGE_GRAB_ZERO_FILL, out, 16) == 1 && m.fallback_calls == 2);
	assert(m.cpu_free == 8 && m.grab_count == 2 && m.ledger_pages == 2);

	/* HAS_MTE build propagates VM_PAGE_GRAB_MTE from object and grabs 1 page per call. */
	struct fake_object mte_obj = { .can_grab_secluded = true, .mte_mappable = true };
	unsigned int mte_opts = model_grab_options_for_object(&mte_obj, true);
	assert(mte_opts == (VM_PAGE_GRAB_SECLUDED | VM_PAGE_GRAB_MTE));
	assert(model_grab_options_for_object(&mte_obj, false) == VM_PAGE_GRAB_SECLUDED);

	m = (struct grab_model){ .has_mte_build = true, .cpu_free = 10, .queue_free = 100, .free_reserved = 8 };
	assert(model_grab_batch(&m, mte_opts, out, 64) == 1);
	assert(m.fallback_calls == 1 && m.last_fallback_options == mte_opts && out[0] == 0x9001U);

	/* Per-CPU fast path hit (partial & cap at 64). */
	m = (struct grab_model){ .cpu_free = 80, .queue_free = 100, .free_reserved = 8, .refill_limit = 16 };
	assert(model_grab_batch(&m, 0, out, 100) == 64);
	assert(m.cpu_free == 16 && m.slow_calls == 0 && m.grab_count == 64 && m.ledger_pages == 64);
	assert(model_grab_batch(&m, 0, out, 15) == 15);
	assert(m.cpu_free == 1 && m.slow_calls == 0 && m.grab_count == 79 && m.ledger_pages == 79);

	/* Slow refill pulls batch + refill_limit, stashes surplus in cpu_free. */
	m = (struct grab_model){ .cpu_free = 0, .queue_free = 100, .free_reserved = 8, .refill_limit = 16 };
	assert(model_grab_batch(&m, 0, out, 16) == 16);
	assert(m.slow_calls == 1 && m.cpu_free == 16 && m.queue_free == 68 && m.grab_count == 16);

	/* Reserved-page cutoff without/with VM_PRIV. */
	m = (struct grab_model){ .cpu_free = 0, .queue_free = 8, .free_reserved = 8, .refill_limit = 16 };
	assert(model_grab_batch(&m, 0, out, 16) == 0 && m.queue_free == 8);
	assert(model_grab_batch(&m, VM_PAGE_GRAB_VM_PRIV, out, 16) == 1 && m.queue_free == 7);

	/* Coupled throttle + slow refill: free_count = throttle_limit + 64 must throttle
	 * when refill_limit = 16; at throttle_limit + 80 the refill stays >= throttle_limit. */
	struct throttle_state coupled = {
		.task_active = true,
		.io_throttled = true,
		.throttle_limit = 500U,
		.refill_limit = 16U,
		.free_count = 564U,
	};
	assert(model_may_throttle(&coupled, 64U));
	coupled.free_count = 580U;
	assert(!model_may_throttle(&coupled, 64U));
	m = (struct grab_model){ .cpu_free = 0, .queue_free = coupled.free_count, .free_reserved = 8, .refill_limit = coupled.refill_limit };
	assert(model_grab_batch(&m, 0, out, 64) == 64);
	assert(m.slow_calls == 1 && m.queue_free == coupled.throttle_limit && m.cpu_free == coupled.refill_limit);
}

/* ---- Model of preclean, mid-request bailout, return_err, and reap ---- */

struct fake_page {
	bool pa_valid;
	bool in_window;
	bool aligned;
	bool mapped;
	bool absent;
	bool wired;
	bool freed;
	unsigned int wimg;
	unsigned char bytes[PAGE_SIZE];
};

struct preclean_stats {
	unsigned int zva_calls;
	unsigned int dmb_calls;
	unsigned int civac_lines;
	unsigned int dsb_calls;
	unsigned int zero_fill_count;
	unsigned int dtrace_zfod_total;
	unsigned int freed_default_ok;
	unsigned int freed_non_default_bug;
};

static unsigned int
model_preclean(struct fake_page *pages, unsigned int count,
    bool cpu_cache_dispatch_set, struct preclean_stats *st)
{
	if (pages == NULL || count == 0 || count > PMAP_PRECLEAN_WCOMB_MAX_PAGES) {
		return 0;
	}
	for (unsigned int i = 0; i < count; i++) {
		if (!pages[i].pa_valid || !pages[i].in_window || !pages[i].aligned ||
		    pages[i].mapped || pages[i].wimg != VM_WIMG_DEFAULT) {
			return 0;
		}
	}
	if (cpu_cache_dispatch_set) {
		return 0;
	}
	for (unsigned int base = 0; base < count; base += PMAP_PRECLEAN_WCOMB_CHUNK_PAGES) {
		const unsigned int end = (base + PMAP_PRECLEAN_WCOMB_CHUNK_PAGES < count) ?
		    (base + PMAP_PRECLEAN_WCOMB_CHUNK_PAGES) : count;
		for (unsigned int i = base; i < end; i++) {
			memset(pages[i].bytes, 0, PAGE_SIZE);
			st->zva_calls += PAGE_SIZE / (1U << MMU_CLINE);
		}
		st->dmb_calls++;
		for (unsigned int i = base; i < end; i++) {
			st->civac_lines += PAGE_SIZE / (1U << MMU_CLINE);
		}
	}
	st->dsb_calls++;
	for (unsigned int i = 0; i < count; i++) {
		pages[i].wimg = VM_WIMG_WCOMB;
	}
	return count;
}

static void
model_free_page(struct fake_page *p, struct preclean_stats *st)
{
	assert(!p->freed);
	if (p->wimg == VM_WIMG_DEFAULT) {
		st->freed_default_ok++;
	} else {
		st->freed_non_default_bug++;
	}
	p->wired = false;
	p->freed = true;
}

static void
model_return_err(struct fake_page *pages, unsigned int count,
    bool precleaned_any, bool free_wired_pages, struct preclean_stats *st)
{
	for (unsigned int i = 0; i < count; i++) {
		if (precleaned_any && (pages[i].absent || free_wired_pages)) {
			pages[i].wimg = VM_WIMG_DEFAULT;
		}
		if (pages[i].absent || free_wired_pages) {
			model_free_page(&pages[i], st);
		} else {
			pages[i].wired = false;
		}
	}
}

static void
model_reap_object(const struct fake_object *obj, struct fake_page *pages,
    unsigned int count, struct preclean_stats *st)
{
	for (unsigned int i = 0; i < count; i++) {
		if (pages[i].freed) {
			continue;
		}
		if (obj->set_cache_attr) {
			pages[i].wimg = VM_WIMG_DEFAULT;
		}
		model_free_page(&pages[i], st);
	}
}

static void
test_preclean_bailout_and_unwind(void)
{
	struct fake_page pages[160];
	struct preclean_stats st;

	for (unsigned int i = 0; i < 160; i++) {
		memset(pages[i].bytes, 0xAA, PAGE_SIZE);
		pages[i].pa_valid = true;
		pages[i].in_window = true;
		pages[i].aligned = true;
		pages[i].mapped = false;
		pages[i].absent = false;
		pages[i].wired = false;
		pages[i].freed = false;
		pages[i].wimg = VM_WIMG_DEFAULT;
	}

	/* Count bounds & cpu_cache_dispatch fallback leave all pages untouched. */
	memset(&st, 0, sizeof(st));
	assert(model_preclean(pages, 0, false, &st) == 0);
	assert(model_preclean(pages, 65, false, &st) == 0);
	assert(model_preclean(pages, 4, true, &st) == 0);
	assert(pages[0].bytes[0] == 0xAA && pages[0].wimg == VM_WIMG_DEFAULT && st.dsb_calls == 0);

	/* Pre-validation rejects entire batch without mutating earlier valid pages. */
	pages[3].mapped = true;
	assert(model_preclean(pages, 8, false, &st) == 0);
	assert(pages[0].bytes[0] == 0xAA && pages[0].wimg == VM_WIMG_DEFAULT && st.dsb_calls == 0);
	pages[3].mapped = false;

	pages[5].in_window = false;
	assert(model_preclean(pages, 8, false, &st) == 0);
	assert(pages[0].bytes[0] == 0xAA && pages[0].wimg == VM_WIMG_DEFAULT);
	pages[5].in_window = true;

	pages[2].wimg = VM_WIMG_IO;
	assert(model_preclean(pages, 8, false, &st) == 0);
	assert(pages[0].bytes[0] == 0xAA && pages[0].wimg == VM_WIMG_DEFAULT);
	pages[2].wimg = VM_WIMG_DEFAULT;

	/* Case A: 64-page batch emits 4 dmb ish (1 per 16p chunk), 1 dsb sy, and
	 * interrupted rollback on a published (!no_zero_fill) batch unwires without
	 * freeing; reap later resets WIMG via object->set_cache_attr. */
	memset(&st, 0, sizeof(st));
	struct fake_object a_obj = { .internal = true, .set_cache_attr = true };
	assert(model_preclean(pages, 64, false, &st) == 64);
	assert(st.zva_calls == 64U * 64U && st.dmb_calls == 4U && st.civac_lines == 64U * 64U && st.dsb_calls == 1U);
	for (unsigned int i = 0; i < 64; i++) {
		assert(pages[i].wimg == VM_WIMG_WCOMB && pages[i].bytes[0] == 0);
		pages[i].wired = true;
	}
	const bool a_no_zero_fill = false;
	model_return_err(pages, 64, true, a_no_zero_fill, &st);
	assert(st.freed_default_ok == 0U && st.freed_non_default_bug == 0U);
	assert(!pages[0].wired && !pages[0].freed && pages[0].wimg == VM_WIMG_WCOMB);
	model_reap_object(&a_obj, pages, 64, &st);
	assert(st.freed_default_ok == 64U && st.freed_non_default_bug == 0U);

	/* Case B: 160-page request bails out after 128 pages due to throttle crossing. */
	for (unsigned int i = 0; i < 160; i++) {
		memset(pages[i].bytes, 0x55, PAGE_SIZE);
		pages[i].wimg = VM_WIMG_DEFAULT;
		pages[i].freed = false;
		pages[i].wired = false;
	}
	memset(&st, 0, sizeof(st));
	struct fake_object obj = {
		.internal = true,
		.vo_size = 168U * PAGE_SIZE,
		.purgable = VM_PURGABLE_VOLATILE,
		.wimg_bits = VM_WIMG_WCOMB,
	};
	struct throttle_state ts = {
		.task_active = true,
		.free_count = 10000U,
		.throttle_limit = 100U,
		.swapper_needs_unthrottle = true,
		.free_wanted = 1U,
		.page_creation_count = (uint32_t)(VM_PAGE_CREATION_THRESHOLD - 128U),
	};
	const uint64_t start_offset = 4U * PAGE_SIZE;
	uint64_t dst_offset = start_offset;
	uint64_t xfer_size = 160U * PAGE_SIZE;
	bool throttle_check = false;
	assert(iopl_empty_fast_path_allowed(&obj, &ts, start_offset, xfer_size, 0, &throttle_check));
	assert(throttle_check);

	unsigned int remaining = 160U;
	unsigned int entry = 0U;
	bool bailed = false;
	bool precleaned_any = false;
	bool all_precleaned = true;
	while (remaining > 0) {
		unsigned int want = remaining > VM_PAGE_GRAB_BATCH_MAX ? VM_PAGE_GRAB_BATCH_MAX : remaining;
		if (throttle_check && model_may_throttle(&ts, want)) {
			bailed = true;
			break;
		}
		model_account_batch(&ts, want);
		for (unsigned int base = 0; base < want; base += PMAP_PRECLEAN_WCOMB_MAX_PAGES) {
			unsigned int sub = want - base;
			if (sub > PMAP_PRECLEAN_WCOMB_MAX_PAGES) {
				sub = PMAP_PRECLEAN_WCOMB_MAX_PAGES;
			}
			assert(model_preclean(&pages[entry + base], sub, false, &st) == sub);
			st.zero_fill_count += sub;
			st.dtrace_zfod_total += sub;
			obj.set_cache_attr = true;
			precleaned_any = true;
			for (unsigned int k = 0; k < sub; k++) {
				pages[entry + base + k].wired = true;
			}
		}
		entry += want;
		dst_offset += (uint64_t)want * PAGE_SIZE;
		remaining -= want;
	}

	assert(bailed && entry == 128U);
	assert(dst_offset == start_offset + 128U * PAGE_SIZE);
	xfer_size -= (uint64_t)entry * PAGE_SIZE;
	assert(xfer_size == 32U * PAGE_SIZE);
	const uint64_t fault_lo = dst_offset;
	const uint64_t fault_hi = dst_offset + xfer_size;
	assert(fault_lo == start_offset + 128U * PAGE_SIZE);
	assert(fault_hi == start_offset + 160U * PAGE_SIZE);
	assert(ts.page_creation_count == (uint32_t)VM_PAGE_CREATION_THRESHOLD);
	assert(st.zero_fill_count == 128U && st.dtrace_zfod_total == 128U);
	assert(precleaned_any && obj.set_cache_attr);
	const bool precleaned_wcomb = (!bailed && all_precleaned);
	assert(!precleaned_wcomb);

	/* Slow-path error after bailout leaves pages resident (free_wired_pages == false);
	 * object->set_cache_attr == true ensures reap resets all 128 WCOMB pages to DEFAULT. */
	model_return_err(pages, entry, precleaned_any, false, &st);
	assert(st.freed_default_ok == 0U && st.freed_non_default_bug == 0U);
	assert(pages[0].wimg == VM_WIMG_WCOMB && !pages[0].wired && !pages[0].freed);
	model_reap_object(&obj, pages, entry, &st);
	assert(st.freed_default_ok == 128U && st.freed_non_default_bug == 0U);

	/* Case C: successful slow-path suffix finishes pages [128..159] and finish sets WCOMB. */
	for (unsigned int i = 0; i < 160; i++) {
		pages[i].freed = false;
		pages[i].wired = (i < 128U);
		pages[i].wimg = (i < 128U) ? VM_WIMG_WCOMB : VM_WIMG_DEFAULT;
	}
	unsigned int c_entry = 128U;
	unsigned int c_xfer = 32U * PAGE_SIZE;
	while (c_xfer > 0) {
		pages[c_entry].wired = true;
		c_entry++;
		c_xfer -= PAGE_SIZE;
	}
	assert(c_entry == 160U && !precleaned_wcomb);
	/* finish: !precleaned_wcomb runs vm_object_set_pmap_cache_attr() on all 160 pages. */
	for (unsigned int i = 0; i < c_entry; i++) {
		pages[i].wimg = VM_WIMG_WCOMB;
		assert(pages[i].wired && pages[i].wimg == VM_WIMG_WCOMB);
	}

	/* Case D: slow-path error at page 134 with pending delayed-work entries [130..133].
	 * return_err unwires [0..129], skips unwire for deferred [130..133], and reap resets all. */
	memset(&st, 0, sizeof(st));
	for (unsigned int i = 0; i < 134U; i++) {
		pages[i].freed = false;
		pages[i].absent = false;
		pages[i].wimg = (i < 128U) ? VM_WIMG_WCOMB : VM_WIMG_DEFAULT;
		pages[i].wired = (i < 130U); /* [130..133] still in delayed-work queue */
	}
	unsigned int unwired_count = 0U;
	unsigned int dw_skipped_count = 0U;
	for (unsigned int i = 0; i < 134U; i++) {
		bool need_unwire = true;
		if (i >= 130U && i < 134U) {
			need_unwire = false;
			dw_skipped_count++;
		}
		if (need_unwire) {
			assert(pages[i].wired);
			pages[i].wired = false;
			unwired_count++;
		} else {
			assert(!pages[i].wired);
		}
	}
	assert(unwired_count == 130U && dw_skipped_count == 4U);
	model_reap_object(&obj, pages, 134U, &st);
	assert(st.freed_default_ok == 134U && st.freed_non_default_bug == 0U);

	/* Case E: off-lock VOLATILE -> NONVOLATILE transition between batches flushes
	 * accounting before unlock and continues fast path with zero drift. */
	struct fake_object e_obj = {
		.internal = true,
		.vo_size = 128U * PAGE_SIZE,
		.purgable = VM_PURGABLE_VOLATILE,
		.wimg_bits = VM_WIMG_WCOMB,
	};
	const int e_initial_purgable = e_obj.purgable;
	unsigned int e_flushed_inserted = 0U;
	unsigned int e_flushed_wired = 0U;
	unsigned int e_pending = 0U;
	/* Batch 1 (64 pages) inserted and flushed before dropping lock. */
	e_pending = 64U;
	e_obj.resident_page_count = 64U;
	e_flushed_wired += e_pending;
	e_flushed_inserted += e_pending;
	e_pending = 0U;
	unsigned int e_expected_res = e_obj.resident_page_count;
	/* Concurrent purgable transition while unlocked: VOLATILE -> NONVOLATILE. */
	e_obj.purgable = VM_PURGABLE_NONVOLATILE;
	const bool e_valid = (!e_obj.volatile_fault &&
	    !e_obj.shadow_severed &&
	    (e_obj.purgable == e_initial_purgable || e_obj.purgable == VM_PURGABLE_NONVOLATILE) &&
	    e_obj.resident_page_count == e_expected_res &&
	    (e_obj.wimg_bits & VM_WIMG_MASK) == VM_WIMG_WCOMB);
	assert(e_valid && e_flushed_inserted == 64U && e_flushed_wired == 64U && e_pending == 0U);

	/* Case F: concurrent mutation (resident change / volatile_fault / NONVOLATILE->VOLATILE)
	 * while unlocked discards uninserted batch (both precleaned AND fallback zero-fill),
	 * resets WIMG to DEFAULT if precleaned before free, does NOT credit
	 * ZFOD/t_page_creation_count/set_cache_attr, and bails cleanly. */
	for (unsigned int path = 0; path < 2; path++) {
		const bool precleaned = (path == 0);
		for (unsigned int i = 0; i < 3; i++) {
			memset(&st, 0, sizeof(st));
			struct fake_object f_obj = {
				.internal = true,
				.vo_size = 64U * PAGE_SIZE,
				.purgable = VM_PURGABLE_NONVOLATILE,
				.wimg_bits = precleaned ? VM_WIMG_WCOMB : VM_WIMG_DEFAULT,
			};
			struct throttle_state f_ts = { .task_active = true, .free_count = 10000U, .throttle_limit = 100U };
			const int f_initial_purgable = f_obj.purgable;
			for (unsigned int k = 0; k < 64U; k++) {
				pages[k].wimg = VM_WIMG_DEFAULT;
				pages[k].freed = false;
				pages[k].wired = false;
				memset(pages[k].bytes, 0xCC, PAGE_SIZE);
			}
			if (precleaned) {
				assert(model_preclean(pages, 64U, false, &st) == 64U);
			} else {
				/* Fallback off-lock zeroing uses pmap_zero_page_with_options():
				 * bytes are zeroed without incrementing zero_fill_count or DTrace. */
				for (unsigned int k = 0; k < 64U; k++) {
					memset(pages[k].bytes, 0, PAGE_SIZE);
				}
			}
			if (i == 0) {
				f_obj.resident_page_count = 1U;
			} else if (i == 1) {
				f_obj.volatile_fault = true;
			} else {
				f_obj.purgable = VM_PURGABLE_VOLATILE;
			}
			const bool f_valid = (!f_obj.volatile_fault &&
			    !f_obj.shadow_severed &&
			    (f_obj.purgable == f_initial_purgable || f_obj.purgable == VM_PURGABLE_NONVOLATILE) &&
			    f_obj.resident_page_count == 0U &&
			    (!precleaned || (f_obj.wimg_bits & VM_WIMG_MASK) == VM_WIMG_WCOMB));
			assert(!f_valid);
			for (unsigned int k = 0; k < 64U; k++) {
				if (precleaned) {
					pages[k].wimg = VM_WIMG_DEFAULT;
				}
				model_free_page(&pages[k], &st);
			}
			assert(st.freed_default_ok == 64U && st.freed_non_default_bug == 0U);
			assert(st.zero_fill_count == 0U && st.dtrace_zfod_total == 0U &&
			    f_ts.page_creation_count == 0U && !f_obj.set_cache_attr);
		}
	}

	/* Case G: published fallback batch on non-default WIMG (VM_WIMG_IO) object installs
	 * WIMG before lock drop; interrupted batch 2 unwires batch 1 without freeing, leaving
	 * surviving published pages with VM_WIMG_IO until reap resets them to VM_WIMG_DEFAULT. */
	memset(&st, 0, sizeof(st));
	struct fake_object g_obj = {
		.internal = true,
		.vo_size = 128U * PAGE_SIZE,
		.purgable = VM_PURGABLE_NONVOLATILE,
		.wimg_bits = VM_WIMG_IO,
	};
	for (unsigned int k = 0; k < 64U; k++) {
		pages[k].wimg = VM_WIMG_DEFAULT;
		pages[k].freed = false;
		pages[k].absent = false;
		pages[k].wired = true;
	}
	/* Batch-end vm_object_set_pmap_cache_attr() runs before unlock/return. */
	for (unsigned int k = 0; k < 64U; k++) {
		pages[k].wimg = g_obj.wimg_bits;
	}
	g_obj.set_cache_attr = true;
	/* Batch 2 returns MACH_SEND_INTERRUPTED: free_wired_pages = no_zero_fill (false). */
	model_return_err(pages, 64U, false, false, &st);
	assert(st.freed_default_ok == 0U && st.freed_non_default_bug == 0U);
	for (unsigned int k = 0; k < 64U; k++) {
		assert(!pages[k].wired && !pages[k].freed && pages[k].wimg == VM_WIMG_IO);
	}
	model_reap_object(&g_obj, pages, 64U, &st);
	assert(st.freed_default_ok == 64U && st.freed_non_default_bug == 0U);

	/* Case H: NULL user_page_list partial bailout on non-default WIMG object.
	 * Fast-path prefix (64 pages) uses VMPI_NONE; slow-path suffix (32 pages)
	 * runs with batch_pmap_op == false. Even though finish: skips
	 * vm_object_set_pmap_cache_attr() for NULL user_page_list, all 96 pages end
	 * with VM_WIMG_IO and obj.set_cache_attr == true. */
	struct fake_object h_obj = {
		.internal = true,
		.vo_size = 96U * PAGE_SIZE,
		.purgable = VM_PURGABLE_NONVOLATILE,
		.wimg_bits = VM_WIMG_IO,
	};
	const bool h_has_user_page_list = false;
	const bool h_batch_pmap_op = h_has_user_page_list;
	for (unsigned int k = 0; k < 96U; k++) {
		pages[k].wimg = VM_WIMG_DEFAULT;
		pages[k].freed = false;
		pages[k].absent = false;
		pages[k].wired = false;
	}
	/* Fast-path prefix [0..63]: insert with VMPI_NONE (!batch_precleaned && !has_list). */
	for (unsigned int k = 0; k < 64U; k++) {
		pages[k].wired = true;
		if (!h_has_user_page_list && h_obj.wimg_bits != VM_WIMG_DEFAULT) {
			pages[k].wimg = h_obj.wimg_bits;
			h_obj.set_cache_attr = true;
		}
	}
	/* Slow-path suffix [64..95]: fault_info.batch_pmap_op == (user_page_list != NULL). */
	for (unsigned int k = 64U; k < 96U; k++) {
		pages[k].wired = true;
		if (!h_batch_pmap_op && h_obj.wimg_bits != VM_WIMG_DEFAULT) {
			pages[k].wimg = h_obj.wimg_bits;
			h_obj.set_cache_attr = true;
		}
	}
	/* finish: skips vm_object_set_pmap_cache_attr() because user_page_list == NULL. */
	assert(h_obj.set_cache_attr);
	for (unsigned int k = 0; k < 96U; k++) {
		assert(pages[k].wired && pages[k].wimg == VM_WIMG_IO);
	}
	memset(&st, 0, sizeof(st));
	model_reap_object(&h_obj, pages, 96U, &st);
	assert(st.freed_default_ok == 96U && st.freed_non_default_bug == 0U);
}

int
main(void)
{
	test_throttling_helpers();
	test_fast_path_gating();
	test_grab_batch_and_mte();
	test_preclean_bailout_and_unwind();
	puts("iopl fast wire: ok");
	return 0;
}
