/* SPDX-License-Identifier: MIT */
/*
 * Host unit test comparing the fast-reap optimization logic against an
 * independent upstream reference model for:
 *   - pmap_batch_recycle_unmapped_pages() (exact arm64 WIMG constants,
 *     locked PVH type checks, terminal panic model, and unrelated-bit preservation)
 *   - vm_page_free_prepare_queues_reap() (active-only batching; inactive-internal
 *     preserves exact per-page purgeable token and inactive balancing semantics)
 *   - vm_page_free_list_reaped() (shared VMP_FREE_BATCH_SIZE prepend/pop accumulator,
 *     exact preparation/submission/consumption ordering, fictitious slots, and
 *     isolated pp_attr_table state comparison against upstream)
 */
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PAGE_SIZE 4096U
#define ptoa(pn) ((uint64_t)(pn) * PAGE_SIZE)
#define ptoa_64(n) ((int64_t)(n) * (int64_t)PAGE_SIZE)
#define pa_index(pa) ((unsigned int)((pa) / PAGE_SIZE))

#define PVH_TYPE_NULL 0ULL
#define PVH_TYPE_PTEP 2ULL
#define PVH_TYPE_MASK 3ULL
#define PVH_FLAG_CPU  (1ULL << 62)

#define PP_ATTR_WIMG_MASK  0x003FU
#define PP_ATTR_REFERENCED 0x0040U
#define PP_ATTR_MODIFIED   0x0080U
#define PP_ATTR_INTERNAL   0x0100U
#define PP_ATTR_REUSABLE   0x0200U
#define PP_ATTR_ALTACCT    0x0400U
#define PP_ATTR_NOENCRYPT  0x0800U
#define PP_ATTR_UNRELATED  (PP_ATTR_REFERENCED | PP_ATTR_MODIFIED | PP_ATTR_INTERNAL | PP_ATTR_REUSABLE | PP_ATTR_ALTACCT)

/* Exact values from XNU osfmk/arm/memory_types.h */
#define VM_WIMG_DEFAULT     0x02U /* COPYBACK */
#define VM_WIMG_COPYBACK    0x02U
#define VM_WIMG_INNERWBACK  0x12U
#define VM_WIMG_WCOMB       0x06U
#define VM_WIMG_WTHRU       0x0bU
#define VM_WIMG_IO          0x07U
#define VM_WIMG_USE_DEFAULT 0x80U

#define VMP_FREE_BATCH_SIZE 64U
#define PMAP_BATCH_RECYCLE_PREFETCH_DISTANCE 16U
#define PMAP_BATCH_RECYCLE_PREEMPT_CHUNK     64U
#define MAX_PAGES 512U
#define NUM_BUCKETS 64U
#define BUCKETS_PER_LOCK 4U

#define VM_PURGABLE_DENY        0
#define VM_PURGABLE_NONVOLATILE 1
#define VM_PURGABLE_VOLATILE    2
#define VM_PURGABLE_EMPTY       3

#define VM_PAGE_NOT_ON_Q              0
#define VM_PAGE_ON_ACTIVE_Q           1
#define VM_PAGE_ON_INACTIVE_INTERNAL_Q 2
#define VM_PAGE_IS_WIRED              4
#define VM_PAGE_SPECIAL_Q_EMPTY       0

#define __probable(x)   __builtin_expect(!!(x), 1)
#define __improbable(x) __builtin_expect(!!(x), 0)

typedef uint32_t ppnum_t;
typedef uint64_t pmap_paddr_t;
typedef uint16_t pp_attr_t;
typedef int64_t  ledger_amount_t;

/* Exact stacked pmap_wimg_needs_sync() from vm-write-the-cache-back patch */
static bool pmap_wimg_needs_sync(unsigned int wimg_bits_prev, unsigned int wimg_bits_new)
{
    return (wimg_bits_prev != wimg_bits_new) &&
           ((wimg_bits_prev == VM_WIMG_COPYBACK) ||
           ((wimg_bits_prev == VM_WIMG_INNERWBACK) &&
           (wimg_bits_new != VM_WIMG_COPYBACK)) ||
           ((wimg_bits_prev == VM_WIMG_WTHRU) &&
           ((wimg_bits_new != VM_WIMG_COPYBACK) || (wimg_bits_new != VM_WIMG_INNERWBACK))));
}

/* ---- pmap model with terminal panic ---- */
static uint64_t g_pv_head_table[MAX_PAGES];
static volatile pp_attr_t g_pp_attr_table[MAX_PAGES];
static bool g_pvh_locked[MAX_PAGES];
static bool g_pa_valid_override[MAX_PAGES];
static bool g_use_pa_valid_override;

static jmp_buf g_panic_jmp;
static bool g_catch_panic;
static int g_set_cache_calls;
static int g_recycle_calls;
static int g_clear_noencrypt_calls;
static int g_ppattr_atomic_clears;
static int g_pvh_lock_calls;
static int g_panics;
static int g_prefetch_count;
static int g_preempt_level;
static int g_expected_fb_preempt;
static int g_outer_preempt_level;
static int g_disable_preempt_calls;
static int g_enable_preempt_calls;

static void disable_preemption(void)
{
    g_preempt_level++;
    g_disable_preempt_calls++;
}

static void enable_preemption(void)
{
    assert(g_preempt_level > 0);
    g_preempt_level--;
    g_enable_preempt_calls++;
}

static void sim_panic(void)
{
    g_panics++;
    if (g_catch_panic) {
        longjmp(g_panic_jmp, 1);
    }
    abort();
}

static bool pa_valid(pmap_paddr_t pa)
{
    unsigned int idx = pa_index(pa);
    if (idx >= MAX_PAGES) {
        return false;
    }
    return g_use_pa_valid_override ? g_pa_valid_override[idx] : true;
}

static uint64_t *pai_to_pvh(unsigned int pai)
{
    return &g_pv_head_table[pai];
}

static bool pvh_test_type_unlocked(uint64_t *pvh, uint64_t type)
{
    return (*pvh & PVH_TYPE_MASK) == type;
}

static bool pvh_test_type_locked(unsigned int pai, uint64_t type)
{
    assert(g_pvh_locked[pai]);
    return pvh_test_type_unlocked(pai_to_pvh(pai), type);
}

static void pvh_lock(unsigned int pai)
{
    assert(!g_pvh_locked[pai]);
    g_preempt_level++; /* hw_lock_bit() disables preemption while held */
    g_pvh_locked[pai] = true;
    g_pvh_lock_calls++;
}

static void pvh_unlock(unsigned int pai)
{
    assert(g_pvh_locked[pai]);
    g_pvh_locked[pai] = false;
    assert(g_preempt_level > 0);
    g_preempt_level--;
}

static void ppattr_clear_bits_locked(unsigned int pai, pp_attr_t bits)
{
    if (bits & PP_ATTR_WIMG_MASK) {
        assert(g_pvh_locked[pai]);
    }
    g_ppattr_atomic_clears++;
    g_pp_attr_table[pai] = (pp_attr_t)(g_pp_attr_table[pai] & ~bits);
}

static void pmap_set_cache_attributes_sim(ppnum_t pn, unsigned int cacheattr)
{
    assert(g_preempt_level == g_expected_fb_preempt);
    g_set_cache_calls++;
    if (cacheattr & VM_WIMG_USE_DEFAULT) {
        cacheattr = VM_WIMG_DEFAULT;
    }
    unsigned int pai = pa_index(ptoa(pn));
    assert(!g_pvh_locked[pai]);
    pvh_lock(pai);
    g_pp_attr_table[pai] = (pp_attr_t)((g_pp_attr_table[pai] & ~PP_ATTR_WIMG_MASK) | (cacheattr & PP_ATTR_WIMG_MASK));
    pvh_unlock(pai);
}

static void pmap_recycle_page_sim(ppnum_t pn)
{
    assert(g_preempt_level == g_expected_fb_preempt);
    g_recycle_calls++;
    if (!pa_valid(ptoa(pn)) || !pvh_test_type_unlocked(pai_to_pvh(pa_index(ptoa(pn))), PVH_TYPE_NULL)) {
        sim_panic();
    }
}

static void pmap_clear_noencrypt_sim(ppnum_t pn)
{
    assert(g_preempt_level == g_expected_fb_preempt);
    g_clear_noencrypt_calls++;
    pmap_paddr_t pa = ptoa(pn);
    if (!pa_valid(pa)) {
        return;
    }
    g_pp_attr_table[pa_index(pa)] = (pp_attr_t)(g_pp_attr_table[pa_index(pa)] & ~PP_ATTR_NOENCRYPT);
}

static void pmap_batch_recycle_unmapped_pages_sim(const ppnum_t *pns, unsigned int count, bool reset_wimg, bool dev_debug)
{
    const int entry_preempt = g_preempt_level;
    g_outer_preempt_level = entry_preempt;
    for (unsigned int start = 0; start < count; ) {
        const unsigned int rem = count - start;
        const unsigned int chunk = rem > PMAP_BATCH_RECYCLE_PREEMPT_CHUNK ?
            PMAP_BATCH_RECYCLE_PREEMPT_CHUNK : rem;
        const unsigned int end = start + chunk;
        disable_preemption();
        g_outer_preempt_level++;
        for (unsigned int i = start; i < end; i++) {
            assert(g_preempt_level == entry_preempt + 1);
            if (end - i > PMAP_BATCH_RECYCLE_PREFETCH_DISTANCE) {
                const pmap_paddr_t pf_pa = ptoa(pns[i + PMAP_BATCH_RECYCLE_PREFETCH_DISTANCE]);
                if (__probable(pa_valid(pf_pa))) {
                    const unsigned int pf_pai = pa_index(pf_pa);
                    __builtin_prefetch(pai_to_pvh(pf_pai), 1, 0);
                    __builtin_prefetch((const void *)(uintptr_t)&g_pp_attr_table[pf_pai], 1, 0);
                    g_prefetch_count++;
                }
            }

            const ppnum_t pn = pns[i];
            const pmap_paddr_t pa = ptoa(pn);
            if (__improbable(!pa_valid(pa))) {
                enable_preemption();
                g_outer_preempt_level--;
                pmap_recycle_page_sim(pn);
                disable_preemption();
                g_outer_preempt_level++;
                continue;
            }

            const unsigned int pai = pa_index(pa);
            pvh_lock(pai);
            assert(g_preempt_level == entry_preempt + 2);
            if (__improbable(!pvh_test_type_locked(pai, PVH_TYPE_NULL))) {
                pvh_unlock(pai);
                enable_preemption();
                g_outer_preempt_level--;
                if (reset_wimg) {
                    pmap_set_cache_attributes_sim(pn, 0);
                }
                pmap_recycle_page_sim(pn);
                pmap_clear_noencrypt_sim(pn);
                disable_preemption();
                g_outer_preempt_level++;
                continue;
            }

            const pp_attr_t attr = g_pp_attr_table[pai];
            pp_attr_t clear_mask = 0;
            if (reset_wimg) {
                const unsigned int wimg_prev = (attr & PP_ATTR_WIMG_MASK) ?
                    (attr & PP_ATTR_WIMG_MASK) : VM_WIMG_DEFAULT;
                if (__improbable(pmap_wimg_needs_sync(wimg_prev, VM_WIMG_DEFAULT))) {
                    pvh_unlock(pai);
                    enable_preemption();
                    g_outer_preempt_level--;
                    pmap_set_cache_attributes_sim(pn, 0);
                    pmap_recycle_page_sim(pn);
                    pmap_clear_noencrypt_sim(pn);
                    disable_preemption();
                    g_outer_preempt_level++;
                    continue;
                }
                clear_mask |= PP_ATTR_WIMG_MASK;
            }
            if (dev_debug) {
                clear_mask |= PP_ATTR_NOENCRYPT;
            }
            if ((attr & clear_mask) != 0) {
                ppattr_clear_bits_locked(pai, clear_mask);
            }
            pvh_unlock(pai);
        }
        enable_preemption();
        g_outer_preempt_level--;
        start = end;
    }
    assert(g_preempt_level == entry_preempt && g_outer_preempt_level == entry_preempt);
}

/* ---- Queue/purgeable & prepend/pop free-list model ---- */
struct sim_object;
struct sim_page {
    struct sim_page *vmp_snext;
    struct sim_object *vmp_object;
    uint64_t vmp_offset;
    ppnum_t vmp_phys_page;
    uint32_t id;
    uint8_t vmp_q_state;
    uint8_t vmp_on_specialq;
    void *specialq_next;
    void *specialq_prev;
    bool vmp_tabled;
    bool vmp_hashed;
    bool vmp_canonical;
    bool vmp_fictitious;
    bool vmp_laundry;
    bool vmp_realtime;
    bool vmp_gobbled;
    bool vmp_cleaning;
    bool vmp_reusable;
    bool vmp_pmapped;
    bool vmp_wpmapped;
    bool vmp_busy;
};

struct sim_page_list {
    struct sim_page *head;
    unsigned int count;
};

static void sim_list_push(struct sim_page_list *list, struct sim_page *mem)
{
    mem->vmp_snext = list->head;
    list->head = mem;
    list->count++;
}

static struct sim_page *sim_list_pop(struct sim_page **head)
{
    struct sim_page *mem = *head;
    *head = mem->vmp_snext;
    mem->vmp_snext = NULL;
    return mem;
}

struct sim_object {
    bool internal;
    bool object_is_shared_cache;
    bool all_reusable;
    bool is_kernel;
    bool is_compressor;
    bool set_cache_attr;
    bool has_ledger;
    uint8_t purgable;
    unsigned int resident_page_count;
    unsigned int wired_page_count;
    unsigned int reusable_page_count;
    ledger_amount_t ledger_nonvolatile;
    ledger_amount_t ledger_footprint;
    ledger_amount_t ledger_volatile;
};

struct vm_state {
    unsigned int active_count;
    unsigned int inactive_count;
    unsigned int anonymous_count;
    unsigned int cleaned_count;
    unsigned int pageable_internal_count;
    int64_t token_pages;
    int64_t new_pages;
    int64_t token_new_pagecount;
    int64_t vm_page_internal_count;
    int64_t vm_page_purgeable_count;
    int64_t reusable_count;
    int64_t reused_remove;
    int purgeable_pages_advanced;
    int balance_calls;
    int fictitious_released;
    uint32_t prep_order[256];
    unsigned int prep_len;
    uint32_t consume_order[256];
    unsigned int consume_len;
    unsigned int batch_sizes[16];
    unsigned int batch_count;
};

static uint32_t g_buckets[NUM_BUCKETS];
static uint32_t g_bucket_locks[NUM_BUCKETS / BUCKETS_PER_LOCK];

static void submit_free_list(struct vm_state *st, struct sim_page_list *list)
{
    assert(list->count <= VMP_FREE_BATCH_SIZE);
    assert(st->batch_count < 16);
    st->batch_sizes[st->batch_count++] = list->count;
    while (list->head) {
        struct sim_page *mem = sim_list_pop(&list->head);
        st->consume_order[st->consume_len++] = mem->id;
    }
    list->count = 0;
}

static void check_purgeable_invariant(const struct vm_state *st)
{
    int64_t tracked = st->token_pages + st->new_pages + st->token_new_pagecount;
    assert(tracked >= 0);
    assert((unsigned int)tracked == st->inactive_count - st->cleaned_count);
}

static void upstream_prepare_one(struct vm_state *st, struct sim_page *p)
{
    if (p->vmp_q_state == VM_PAGE_ON_ACTIVE_Q) {
        st->active_count--;
        st->pageable_internal_count--;
        p->vmp_q_state = VM_PAGE_NOT_ON_Q;
    } else if (p->vmp_q_state == VM_PAGE_ON_INACTIVE_INTERNAL_Q) {
        st->inactive_count--;
        st->anonymous_count--;
        st->pageable_internal_count--;
        if (st->token_pages > 0) {
            st->token_pages--;
        } else {
            st->new_pages--;
        }
        st->purgeable_pages_advanced++;
        st->balance_calls++;
        check_purgeable_invariant(st);
        p->vmp_q_state = VM_PAGE_NOT_ON_Q;
    } else {
        p->vmp_q_state = VM_PAGE_NOT_ON_Q;
    }
}

static void reap_flush_sim(struct vm_state *st, unsigned int *active_removed)
{
    if (*active_removed != 0) {
        unsigned int n = *active_removed;
        *active_removed = 0;
        st->active_count -= n;
        st->pageable_internal_count -= n;
    }
}

static void reap_prepare_sim(
    struct vm_state *st,
    struct sim_object *obj,
    struct sim_page *p,
    unsigned int *active_removed)
{
    if (obj->internal &&
        !obj->is_kernel &&
        !obj->is_compressor &&
        p->vmp_q_state == VM_PAGE_ON_ACTIVE_Q &&
        !p->vmp_laundry &&
        !p->vmp_realtime &&
        !p->vmp_gobbled &&
        p->vmp_on_specialq == VM_PAGE_SPECIAL_Q_EMPTY &&
        !p->vmp_fictitious) {
        assert(!p->vmp_cleaning);
        assert(p->vmp_object == obj);
        assert(p->specialq_next == NULL && p->specialq_prev == NULL);
        p->vmp_q_state = VM_PAGE_NOT_ON_Q;
        (*active_removed)++;
        return;
    }
    reap_flush_sim(st, active_removed);
    upstream_prepare_one(st, p);
}

static void slow_prepare_and_push(struct vm_state *st, struct sim_page *mem, bool reset_cache_attr, struct sim_page_list *list)
{
    if (reset_cache_attr && !mem->vmp_fictitious) {
        pmap_set_cache_attributes_sim(mem->vmp_phys_page, 0);
    }
    if (mem->vmp_tabled && mem->vmp_object) {
        struct sim_object *o = mem->vmp_object;
        if (mem->vmp_hashed) {
            mem->vmp_hashed = false;
        }
        assert(o->resident_page_count > 0);
        o->resident_page_count--;
        if (mem->vmp_reusable) {
            assert(o->reusable_page_count > 0);
            o->reusable_page_count--;
            assert(o->reusable_page_count <= o->resident_page_count);
            mem->vmp_reusable = false;
            st->reusable_count--;
            st->reused_remove++;
        }
        if (o->internal) {
            st->vm_page_internal_count--;
            if (o->purgable == VM_PURGABLE_VOLATILE) {
                st->vm_page_purgeable_count--;
            }
            if (o->has_ledger) {
                if (o->purgable == VM_PURGABLE_NONVOLATILE || o->purgable == VM_PURGABLE_DENY) {
                    o->ledger_nonvolatile -= PAGE_SIZE;
                    o->ledger_footprint -= PAGE_SIZE;
                } else {
                    o->ledger_volatile -= PAGE_SIZE;
                }
            }
        }
        mem->vmp_tabled = false;
        mem->vmp_object = NULL;
        mem->vmp_offset = (uint64_t)-1;
    }
    if (mem->vmp_fictitious) {
        st->fictitious_released++;
        st->prep_order[st->prep_len++] = mem->id;
        return;
    }
    pmap_recycle_page_sim(mem->vmp_phys_page);
    mem->vmp_busy = true;
    mem->vmp_pmapped = false;
    mem->vmp_wpmapped = false;
    pmap_clear_noencrypt_sim(mem->vmp_phys_page);
    st->prep_order[st->prep_len++] = mem->id;
    sim_list_push(list, mem);
}

static void free_list_upstream_sim(struct vm_state *st, struct sim_page *freeq, bool reset_cache_attr)
{
    while (freeq) {
        struct sim_page_list list = { 0 };
        while (list.count < VMP_FREE_BATCH_SIZE && freeq) {
            struct sim_page *mem = sim_list_pop(&freeq);
            slow_prepare_and_push(st, mem, reset_cache_attr, &list);
        }
        if (list.count) {
            submit_free_list(st, &list);
        }
    }
}

static void free_reaped_run_sim(
    struct vm_state *st,
    struct sim_object *obj,
    struct sim_page **fast_pages,
    ppnum_t *fast_pns,
    uint32_t *fast_hashes,
    unsigned int n,
    bool reset_cache_attr,
    struct sim_page_list *list)
{
    assert(obj->resident_page_count >= n);
    pmap_batch_recycle_unmapped_pages_sim(fast_pns, n, reset_cache_attr, true);

    for (unsigned int i = 0; i < n; i++) {
        if (i + 4U < n && fast_pages[i + 4U]->vmp_hashed) {
            uint32_t pf_hash = fast_hashes[i + 4U];
            __builtin_prefetch(&g_buckets[pf_hash], 1, 0);
            __builtin_prefetch(&g_bucket_locks[pf_hash / BUCKETS_PER_LOCK], 1, 0);
        }
        struct sim_page *mem = fast_pages[i];
        mem->vmp_hashed = false;
        mem->vmp_tabled = false;
        mem->vmp_object = NULL;
        mem->vmp_offset = (uint64_t)-1;
        mem->vmp_busy = true;
        mem->vmp_pmapped = false;
        mem->vmp_wpmapped = false;
        st->prep_order[st->prep_len++] = mem->id;
        sim_list_push(list, mem);
    }

    obj->resident_page_count -= n;
    assert(obj->resident_page_count >= obj->wired_page_count);
    st->vm_page_internal_count -= (int64_t)n;
    if (obj->purgable == VM_PURGABLE_VOLATILE) {
        st->vm_page_purgeable_count -= (int64_t)n;
    }
    if (obj->has_ledger) {
        ledger_amount_t bytes = ptoa_64(n);
        if (obj->purgable == VM_PURGABLE_NONVOLATILE || obj->purgable == VM_PURGABLE_DENY) {
            obj->ledger_nonvolatile -= bytes;
            obj->ledger_footprint -= bytes;
        } else if (obj->purgable == VM_PURGABLE_VOLATILE || obj->purgable == VM_PURGABLE_EMPTY) {
            obj->ledger_volatile -= bytes;
        }
    }
}

static void free_list_reaped_sim(
    struct vm_state *st,
    struct sim_object *obj,
    struct sim_page *freeq,
    bool reset_cache_attr)
{
    if (!freeq) {
        return;
    }
    if (!obj || !obj->internal || obj->object_is_shared_cache || obj->all_reusable ||
        obj->is_kernel || obj->set_cache_attr) {
        free_list_upstream_sim(st, freeq, reset_cache_attr);
        return;
    }

    while (freeq) {
        struct sim_page_list list = { 0 };
        struct sim_page *fast_pages[VMP_FREE_BATCH_SIZE];
        ppnum_t fast_pns[VMP_FREE_BATCH_SIZE];
        uint32_t fast_hashes[VMP_FREE_BATCH_SIZE];
        unsigned int n = 0;

        while ((list.count + n) < VMP_FREE_BATCH_SIZE && freeq) {
            struct sim_page *mem = sim_list_pop(&freeq);

            if (!mem->vmp_tabled || !mem->vmp_canonical || mem->vmp_object != obj ||
                mem->vmp_q_state != VM_PAGE_NOT_ON_Q || mem->vmp_q_state == VM_PAGE_IS_WIRED ||
                mem->vmp_reusable || mem->vmp_cleaning || mem->vmp_laundry) {
                if (n != 0) {
                    free_reaped_run_sim(st, obj, fast_pages, fast_pns, fast_hashes, n, reset_cache_attr, &list);
                    n = 0;
                }
                slow_prepare_and_push(st, mem, reset_cache_attr, &list);
                continue;
            }
            fast_pages[n] = mem;
            fast_pns[n] = mem->vmp_phys_page;
            fast_hashes[n] = mem->vmp_hashed ? (uint32_t)((mem->vmp_offset / PAGE_SIZE) % NUM_BUCKETS) : 0;
            n++;
        }

        if (n != 0) {
            free_reaped_run_sim(st, obj, fast_pages, fast_pns, fast_hashes, n, reset_cache_attr, &list);
        }
        if (list.count) {
            submit_free_list(st, &list);
        }
    }
}

static void reset_pmap(void)
{
    memset(g_pv_head_table, 0, sizeof(g_pv_head_table));
    memset((void *)(uintptr_t)g_pp_attr_table, 0, sizeof(g_pp_attr_table));
    memset(g_pvh_locked, 0, sizeof(g_pvh_locked));
    memset(g_pa_valid_override, 0, sizeof(g_pa_valid_override));
    g_use_pa_valid_override = false;
    g_catch_panic = false;
    g_set_cache_calls = 0;
    g_recycle_calls = 0;
    g_clear_noencrypt_calls = 0;
    g_ppattr_atomic_clears = 0;
    g_pvh_lock_calls = 0;
    g_panics = 0;
    g_prefetch_count = 0;
    g_preempt_level = 0;
    g_expected_fb_preempt = 0;
    g_disable_preempt_calls = 0;
    g_enable_preempt_calls = 0;
}

static void test_pmap_batch_recycle(void)
{
    /* 1. Fused WCOMB + NOENCRYPT clear under pvh_lock, 16-ahead write prefetch, 1 disable/enable chunk */
    reset_pmap();
    ppnum_t pns[24];
    for (unsigned int i = 0; i < 24; i++) {
        pns[i] = i + 1;
        g_pv_head_table[pns[i]] = PVH_TYPE_NULL | PVH_FLAG_CPU;
        g_pp_attr_table[pns[i]] = VM_WIMG_WCOMB | PP_ATTR_NOENCRYPT | PP_ATTR_UNRELATED;
    }
    pmap_batch_recycle_unmapped_pages_sim(pns, 24, true, true);
    assert(g_pvh_lock_calls == 24);
    assert(g_ppattr_atomic_clears == 24);
    assert(g_set_cache_calls == 0 && g_recycle_calls == 0 && g_clear_noencrypt_calls == 0);
    assert(g_prefetch_count == 8);
    assert(g_disable_preempt_calls == 1 && g_enable_preempt_calls == 1 && g_preempt_level == 0);
    for (unsigned int i = 0; i < 24; i++) {
        assert(!g_pvh_locked[pns[i]]);
        assert(g_pp_attr_table[pns[i]] == PP_ATTR_UNRELATED);
    }

    /* 2. Already-default clean page skips atomic write */
    reset_pmap();
    g_pp_attr_table[5] = PP_ATTR_UNRELATED;
    ppnum_t one[1] = { 5 };
    pmap_batch_recycle_unmapped_pages_sim(one, 1, true, true);
    assert(g_pvh_lock_calls == 1 && g_ppattr_atomic_clears == 0);

    /* 3. Mapped page (PVH_TYPE_PTEP) unlocks and terminates in panic (no post-panic clear) */
    reset_pmap();
    g_catch_panic = true;
    g_pv_head_table[7] = PVH_TYPE_PTEP;
    g_pp_attr_table[7] = VM_WIMG_WCOMB | PP_ATTR_NOENCRYPT;
    one[0] = 7;
    if (setjmp(g_panic_jmp) == 0) {
        pmap_batch_recycle_unmapped_pages_sim(one, 1, true, true);
        assert(0 && "expected terminal panic on mapped page");
    }
    assert(!g_pvh_locked[7]);
    assert(g_preempt_level == 0);
    assert(g_set_cache_calls == 1 && g_recycle_calls == 1 && g_panics == 1);
    assert(g_clear_noencrypt_calls == 0);

    /* 4. WTHRU fallback unlocks AND runs pmap_set_cache_attributes + pmap_recycle_page + pmap_clear_noencrypt */
    reset_pmap();
    g_pv_head_table[10] = PVH_TYPE_NULL;
    g_pp_attr_table[10] = VM_WIMG_WTHRU | PP_ATTR_NOENCRYPT | PP_ATTR_UNRELATED;
    one[0] = 10;
    pmap_batch_recycle_unmapped_pages_sim(one, 1, true, true);
    assert(!g_pvh_locked[10]);
    assert(g_preempt_level == 0);
    assert(g_set_cache_calls == 1 && g_recycle_calls == 1 && g_panics == 0 && g_clear_noencrypt_calls == 1);
    assert(g_pp_attr_table[10] == PP_ATTR_UNRELATED);

    /* 5. !pa_valid terminates in panic via pmap_recycle_page */
    reset_pmap();
    g_catch_panic = true;
    g_use_pa_valid_override = true;
    g_pa_valid_override[11] = false;
    one[0] = 11;
    if (setjmp(g_panic_jmp) == 0) {
        pmap_batch_recycle_unmapped_pages_sim(one, 1, true, true);
        assert(0 && "expected terminal panic on invalid PA");
    }
    assert(g_preempt_level == 0 && g_recycle_calls == 1 && g_panics == 1 && g_clear_noencrypt_calls == 0);

    /* 6. reset_wimg=false preserves WIMG bits while clearing NOENCRYPT */
    reset_pmap();
    g_pv_head_table[12] = PVH_TYPE_NULL;
    g_pp_attr_table[12] = VM_WIMG_WCOMB | PP_ATTR_NOENCRYPT | PP_ATTR_UNRELATED;
    one[0] = 12;
    pmap_batch_recycle_unmapped_pages_sim(one, 1, false, true);
    assert(g_ppattr_atomic_clears == 1);
    assert(g_pp_attr_table[12] == (VM_WIMG_WCOMB | PP_ATTR_UNRELATED));

    /* 7. Release mode (dev_debug=false, reset_wimg=false): zero atomic writes */
    reset_pmap();
    g_pv_head_table[13] = PVH_TYPE_NULL;
    g_pp_attr_table[13] = VM_WIMG_WCOMB | PP_ATTR_NOENCRYPT;
    one[0] = 13;
    pmap_batch_recycle_unmapped_pages_sim(one, 1, false, false);
    assert(g_ppattr_atomic_clears == 0);
    assert(g_pp_attr_table[13] == (VM_WIMG_WCOMB | PP_ATTR_NOENCRYPT));

    /* 8. Multi-chunk prefetch counts & WTHRU fallbacks at chunk start/mid/end */
    const unsigned int counts[] = { 0, 1, 15, 16, 17, 63, 64, 65, 127, 128, 129 };
    const int exp_pf[]          = { 0, 0,  0,  0,  1, 47, 48, 48,  95,  96,  96 };
    for (unsigned int ci = 0; ci < sizeof(counts) / sizeof(counts[0]); ci++) {
        reset_pmap();
        ppnum_t arr[129];
        for (unsigned int j = 0; j < counts[ci]; j++) {
            arr[j] = j + 1;
            g_pv_head_table[arr[j]] = PVH_TYPE_NULL;
            g_pp_attr_table[arr[j]] = VM_WIMG_WCOMB | PP_ATTR_NOENCRYPT | PP_ATTR_UNRELATED;
        }
        pmap_batch_recycle_unmapped_pages_sim(arr, counts[ci], true, true);
        assert(g_prefetch_count == exp_pf[ci]);
        assert(g_preempt_level == 0);
        for (unsigned int j = 0; j < counts[ci]; j++) {
            assert(g_pp_attr_table[arr[j]] == PP_ATTR_UNRELATED);
        }
    }
    reset_pmap();
    ppnum_t mix[129];
    for (unsigned int j = 0; j < 129; j++) {
        mix[j] = j + 1;
        g_pv_head_table[mix[j]] = PVH_TYPE_NULL;
        bool is_fb = (j == 0 || j == 32 || j == 63 || j == 64 || j == 128);
        g_pp_attr_table[mix[j]] = (pp_attr_t)((is_fb ? VM_WIMG_WTHRU : VM_WIMG_WCOMB) | PP_ATTR_NOENCRYPT | PP_ATTR_UNRELATED);
    }
    pmap_batch_recycle_unmapped_pages_sim(mix, 129, true, true);
    assert(g_set_cache_calls == 5 && g_recycle_calls == 5 && g_clear_noencrypt_calls == 5);
    assert(g_preempt_level == 0);
    for (unsigned int j = 0; j < 129; j++) {
        assert(g_pp_attr_table[mix[j]] == PP_ATTR_UNRELATED);
    }

    /* 9. Nonzero incoming preemption level preserved across sync fallback */
    reset_pmap();
    g_preempt_level = 2;
    g_expected_fb_preempt = 2;
    g_pv_head_table[20] = PVH_TYPE_NULL;
    g_pp_attr_table[20] = VM_WIMG_WTHRU | PP_ATTR_NOENCRYPT | PP_ATTR_UNRELATED;
    one[0] = 20;
    pmap_batch_recycle_unmapped_pages_sim(one, 1, true, true);
    assert(g_preempt_level == 2 && g_set_cache_calls == 1 && g_recycle_calls == 1 && g_clear_noencrypt_calls == 1);
    g_preempt_level = 0;
    g_expected_fb_preempt = 0;
}

static void test_queue_reap_matches_upstream_and_preserves_purgeable(void)
{
    struct sim_object obj = { .internal = true };
    struct sim_page pages[129];
    memset(pages, 0, sizeof(pages));

    struct vm_state st_fast = {
        .active_count = 30,
        .inactive_count = 99,
        .anonymous_count = 99,
        .pageable_internal_count = 129,
        .token_pages = 50,
        .new_pages = 49,
    };
    struct vm_state st_ref = st_fast;

    unsigned int active_removed = 0;
    for (unsigned int i = 0; i < 30; i++) {
        pages[i].vmp_object = &obj;
        pages[i].vmp_q_state = VM_PAGE_ON_ACTIVE_Q;
        reap_prepare_sim(&st_fast, &obj, &pages[i], &active_removed);

        struct sim_page ref = pages[i];
        ref.vmp_q_state = VM_PAGE_ON_ACTIVE_Q;
        upstream_prepare_one(&st_ref, &ref);
    }
    assert(active_removed == 30);

    for (unsigned int i = 30; i < 129; i++) {
        pages[i].vmp_object = &obj;
        pages[i].vmp_q_state = VM_PAGE_ON_INACTIVE_INTERNAL_Q;
        reap_prepare_sim(&st_fast, &obj, &pages[i], &active_removed);
        assert(active_removed == 0);

        struct sim_page ref = pages[i];
        ref.vmp_q_state = VM_PAGE_ON_INACTIVE_INTERNAL_Q;
        upstream_prepare_one(&st_ref, &ref);
    }
    reap_flush_sim(&st_fast, &active_removed);

    assert(st_fast.active_count == st_ref.active_count);
    assert(st_fast.inactive_count == st_ref.inactive_count);
    assert(st_fast.anonymous_count == st_ref.anonymous_count);
    assert(st_fast.pageable_internal_count == st_ref.pageable_internal_count);
    assert(st_fast.token_pages == 0 && st_fast.new_pages == 0);
    assert(st_fast.purgeable_pages_advanced == 99);
    assert(st_fast.balance_calls == 99);
    check_purgeable_invariant(&st_fast);
}

static void test_free_list_matches_upstream_exact(void)
{
    const unsigned int total = 140;
    const uint8_t modes[4] = {
        VM_PURGABLE_DENY, VM_PURGABLE_NONVOLATILE, VM_PURGABLE_VOLATILE, VM_PURGABLE_EMPTY
    };

    for (unsigned int m = 0; m < 4; m++) {
        reset_pmap();
        pp_attr_t initial_attrs[MAX_PAGES];
        pp_attr_t fast_attrs[MAX_PAGES];

        struct sim_object obj_fast = {
            .internal = true,
            .has_ledger = true,
            .purgable = modes[m],
            .resident_page_count = total,
            .reusable_page_count = 3,
            .ledger_nonvolatile = ptoa_64(total),
            .ledger_footprint = ptoa_64(total),
            .ledger_volatile = ptoa_64(total),
        };
        struct sim_object obj_ref = obj_fast;
        struct vm_state st_fast = {
            .vm_page_internal_count = total,
            .reusable_count = 3,
        };
        if (modes[m] == VM_PURGABLE_VOLATILE) {
            st_fast.vm_page_purgeable_count = total;
        }
        struct vm_state st_ref = st_fast;

        struct sim_page p_fast[140], p_ref[140];
        memset(p_fast, 0, sizeof(p_fast));
        memset(p_ref, 0, sizeof(p_ref));
        struct sim_page *h_fast = NULL, *h_ref = NULL;
        for (int i = (int)total - 1; i >= 0; i--) {
            p_fast[i].id = (uint32_t)i;
            p_fast[i].vmp_object = &obj_fast;
            p_fast[i].vmp_phys_page = (ppnum_t)(i + 1);
            p_fast[i].vmp_offset = (uint64_t)i * PAGE_SIZE;
            p_fast[i].vmp_tabled = true;
            p_fast[i].vmp_hashed = true;
            p_fast[i].vmp_canonical = true;
            p_fast[i].vmp_pmapped = true;
            p_fast[i].vmp_wpmapped = true;
            p_fast[i].vmp_q_state = VM_PAGE_NOT_ON_Q;
            if (i == 2 || i == 17 || i == 90) {
                p_fast[i].vmp_reusable = true;
            }
            if (i == 3 || i == 64) {
                /* Fictitious pages do not consume canonical free-list slots. */
                p_fast[i].vmp_canonical = false;
                p_fast[i].vmp_fictitious = true;
            }
            p_fast[i].vmp_snext = h_fast;
            h_fast = &p_fast[i];

            p_ref[i] = p_fast[i];
            p_ref[i].vmp_object = &obj_ref;
            p_ref[i].vmp_snext = h_ref;
            h_ref = &p_ref[i];

            g_pp_attr_table[i + 1] = VM_WIMG_WCOMB | PP_ATTR_NOENCRYPT | PP_ATTR_UNRELATED;
        }
        for (unsigned int i = 0; i < MAX_PAGES; i++) {
            initial_attrs[i] = g_pp_attr_table[i];
        }

        /* Run optimized path and snapshot its independent pp_attr_table result. */
        free_list_reaped_sim(&st_fast, &obj_fast, h_fast, true);
        for (unsigned int i = 0; i < MAX_PAGES; i++) {
            fast_attrs[i] = g_pp_attr_table[i];
            g_pp_attr_table[i] = initial_attrs[i];
        }

        /* Run independent upstream reference against restored initial state. */
        free_list_upstream_sim(&st_ref, h_ref, true);

        for (unsigned int i = 0; i < MAX_PAGES; i++) {
            assert(fast_attrs[i] == g_pp_attr_table[i]);
        }
        for (unsigned int i = 0; i < total; i++) {
            if (!p_fast[i].vmp_fictitious) {
                assert(fast_attrs[i + 1] == PP_ATTR_UNRELATED);
            } else {
                assert(fast_attrs[i + 1] == initial_attrs[i + 1]);
            }
        }
        assert(obj_fast.resident_page_count == obj_ref.resident_page_count);
        assert(obj_fast.reusable_page_count == 0 && obj_ref.reusable_page_count == 0);
        assert(obj_fast.ledger_nonvolatile == obj_ref.ledger_nonvolatile);
        assert(obj_fast.ledger_footprint == obj_ref.ledger_footprint);
        assert(obj_fast.ledger_volatile == obj_ref.ledger_volatile);
        assert(st_fast.vm_page_internal_count == st_ref.vm_page_internal_count);
        assert(st_fast.vm_page_purgeable_count == st_ref.vm_page_purgeable_count);
        assert(st_fast.reusable_count == 0 && st_ref.reusable_count == 0);
        assert(st_fast.reused_remove == 3 && st_ref.reused_remove == 3);
        for (unsigned int i = 0; i < total; i++) {
            assert(!p_fast[i].vmp_hashed && !p_ref[i].vmp_hashed);
            assert(!p_fast[i].vmp_reusable && !p_ref[i].vmp_reusable);
            assert(p_fast[i].vmp_tabled == p_ref[i].vmp_tabled);
        }
        assert(st_fast.fictitious_released == 2 && st_ref.fictitious_released == 2);
        assert(st_fast.batch_count == st_ref.batch_count);
        assert(memcmp(st_fast.batch_sizes, st_ref.batch_sizes, st_ref.batch_count * sizeof(unsigned int)) == 0);
        assert(st_fast.prep_len == st_ref.prep_len);
        assert(memcmp(st_fast.prep_order, st_ref.prep_order, st_ref.prep_len * sizeof(uint32_t)) == 0);
        assert(st_fast.consume_len == st_ref.consume_len);
        assert(memcmp(st_fast.consume_order, st_ref.consume_order, st_ref.consume_len * sizeof(uint32_t)) == 0);
    }
}

int main(void)
{
    test_pmap_batch_recycle();
    test_queue_reap_matches_upstream_and_preserves_purgeable();
    test_free_list_matches_upstream_exact();
    printf("PASS: test_vm_reap_fast\n");
    return 0;
}
