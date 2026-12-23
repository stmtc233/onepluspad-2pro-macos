// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure C11 analyzer for GPU and display FrameTrace rings (shared by erhai-bench and host unit tests).
#ifndef ERHAI_FRAME_TRACE_ANALYZE_H
#define ERHAI_FRAME_TRACE_ANALYZE_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../drivers/soc/frametrace/FrameTrace.h"

typedef struct ErhaiDist {
    size_t n;
    double min_v, p50, p95, p99, max_v, mean;
} ErhaiDist;

typedef struct ErhaiTraceSummary {
    uint64_t gpu_events;
    uint64_t display_events;
    int gpu_present;
    int gpu_wrapped;
    int gpu_active;
    int display_wrapped;
    int display_active;
    int capture_complete;
    int display_capture_complete;
    double duration_s;
    double avg_fps;
    uint64_t shown_frames;
    uint64_t flipped_frames;
    uint64_t copied_frames;
    uint64_t long_frames;
    double long_frame_pct;
    double long_frame_threshold_ms;
    uint64_t gpu_retire_irq;
    uint64_t gpu_retire_polled;
    uint64_t swap_mask_base_only;
    uint64_t swap_mask_cursor_only;
    uint64_t swap_mask_cursor_only_kcursor;
    uint64_t swap_mask_mixed;
    uint64_t swap_mask_other;
    uint64_t unmatched_submits;
    uint64_t superseded_base_swaps;
    uint64_t superseded_cursor_swaps;
    uint64_t base_presented_frames;
    uint64_t cursor_presented_updates;
    ErhaiDist frame_ms;
    ErhaiDist base_frame_ms;
    ErhaiDist cursor_update_ms;
    ErhaiDist submit_to_program_ms;
    ErhaiDist submit_to_program_wait_ms;
    ErhaiDist submit_to_program_nowait_ms;
    ErhaiDist queue_to_sync_ms;
    ErhaiDist queue_to_sync_wait_ms;
    ErhaiDist queue_to_sync_nowait_ms;
    ErhaiDist gpu_sync_stage_ms;
    ErhaiDist gpu_sync_nowait_ms;
    ErhaiDist gpu_render_ms;
    ErhaiDist gpu_prior_overlap_ms;
    ErhaiDist gpu_final_tail_ms;
    ErhaiDist fence_wait_ms;
    ErhaiDist fence_to_flip_ms;
    ErhaiDist flip_latch_ms;
    ErhaiDist dpu_latch_us;
    ErhaiDist program_to_shown_ms;
    ErhaiDist submit_to_shown_ms;
    ErhaiDist gpu_freq_mhz;
    double gpu_avg_busy_permille;
    uint64_t gpu_freq_samples;
} ErhaiTraceSummary;

static int erhaiCmpDouble(const void *a, const void *b) {
    double da = *(const double *)a, db = *(const double *)b;
    return (da > db) - (da < db);
}

static inline void erhaiComputeDist(double *vals, size_t n, ErhaiDist *out) {
    memset(out, 0, sizeof(*out));
    out->n = n;
    if (!n) return;
    double sum = 0.0;
    for (size_t i = 0; i < n; ++i) sum += vals[i];
    qsort(vals, n, sizeof(double), erhaiCmpDouble);
    out->min_v = vals[0];
    out->max_v = vals[n - 1];
    out->mean = sum / (double)n;
    out->p50 = vals[(size_t)((n - 1) * 0.50)];
    out->p95 = vals[(size_t)((n - 1) * 0.95)];
    out->p99 = vals[(size_t)((n - 1) * 0.99)];
}

static inline double erhaiTicksToMs(uint64_t dt, uint32_t numer, uint32_t denom) {
    if (!denom) return 0.0;
    return ((double)dt * (double)numer) / ((double)denom * 1e6);
}

typedef struct ErhaiSortEntry {
    ErhaiTraceEntry e;
    size_t idx;
} ErhaiSortEntry;

static int erhaiCmpSortEntry(const void *a, const void *b) {
    const ErhaiSortEntry *sa = (const ErhaiSortEntry *)a;
    const ErhaiSortEntry *sb = (const ErhaiSortEntry *)b;
    if (sa->e.t != sb->e.t) return (sa->e.t > sb->e.t) - (sa->e.t < sb->e.t);
    return (sa->idx > sb->idx) - (sa->idx < sb->idx);
}

// Extract valid entries in chronological order (preserving ring slot order on equal timestamps)
// from a raw sysctl/file buffer (ErhaiTraceHeader + slots).
// Returns 0 on success (caller frees *out_entries), non-zero on invalid header, truncated buffer,
// uncommitted zero-kind slot inside the advertised written range, or allocation failure.
static inline int erhaiTraceDecode(const uint8_t *buf, size_t len, ErhaiTraceHeader *hdr_out,
                            ErhaiTraceEntry **out_entries, size_t *out_count, int *out_wrapped) {
    *out_entries = NULL;
    *out_count = 0;
    if (out_wrapped) *out_wrapped = 0;
    if (!buf || len < sizeof(ErhaiTraceHeader)) return -1;
    ErhaiTraceHeader h;
    memcpy(&h, buf, sizeof(h));
    if (h.magic != ERHAI_TRACE_MAGIC || h.version != ERHAI_TRACE_VERSION ||
        h.entryBytes != sizeof(ErhaiTraceEntry)) {
        return -2;
    }
    if (hdr_out) *hdr_out = h;
    if (h.capacity == 0) return h.next == 0 ? 0 : -3;
    size_t need = sizeof(ErhaiTraceHeader) + (size_t)h.capacity * sizeof(ErhaiTraceEntry);
    if (len < need) return -3;
    if (h.next == 0) return 0;
    const ErhaiTraceEntry *slots = (const ErhaiTraceEntry *)(buf + sizeof(ErhaiTraceHeader));
    size_t count = h.next < (uint64_t)h.capacity ? (size_t)h.next : (size_t)h.capacity;
    int wrapped = h.next > (uint64_t)h.capacity;
    if (out_wrapped) *out_wrapped = wrapped;
    ErhaiSortEntry *tmp = (ErhaiSortEntry *)malloc(count * sizeof(ErhaiSortEntry));
    ErhaiTraceEntry *arr = (ErhaiTraceEntry *)malloc(count * sizeof(ErhaiTraceEntry));
    if (!tmp || !arr) {
        free(tmp);
        free(arr);
        return -4;
    }
    size_t k = 0;
    if (!wrapped) {
        for (size_t i = 0; i < count; ++i) {
            if (slots[i].kind == 0) {
                free(tmp);
                free(arr);
                return -5;
            }
            tmp[k].e = slots[i];
            tmp[k].idx = k;
            ++k;
        }
    } else {
        size_t start = (size_t)(h.next % (uint64_t)h.capacity);
        for (size_t i = 0; i < count; ++i) {
            ErhaiTraceEntry e = slots[(start + i) % (size_t)h.capacity];
            if (e.kind == 0) {
                free(tmp);
                free(arr);
                return -5;
            }
            tmp[k].e = e;
            tmp[k].idx = k;
            ++k;
        }
    }
    if (k > 1) qsort(tmp, k, sizeof(ErhaiSortEntry), erhaiCmpSortEntry);
    for (size_t i = 0; i < k; ++i) arr[i] = tmp[i].e;
    free(tmp);
    *out_entries = arr;
    *out_count = k;
    return 0;
}

// Find the first kErhaiTraceShown (and optionally first kErhaiTraceSwapSubmit) strictly after start_abs.
// Returns 1 if a shown event was found, 0 otherwise.
static inline int erhaiTraceFindFirstShown(const ErhaiTraceEntry *disp, size_t n_disp, uint64_t start_abs,
                                    uint64_t *shown_abs, uint64_t *submit_abs) {
    if (shown_abs) *shown_abs = 0;
    if (submit_abs) *submit_abs = 0;
    int got_submit = 0;
    for (size_t i = 0; i < n_disp; ++i) {
        if (disp[i].t <= start_abs) continue;
        if (!got_submit && disp[i].kind == kErhaiTraceSwapSubmit) {
            if (submit_abs) *submit_abs = disp[i].t;
            got_submit = 1;
        }
        if (disp[i].kind == kErhaiTraceShown) {
            if (shown_abs) *shown_abs = disp[i].t;
            return 1;
        }
    }
    return 0;
}

typedef struct ErhaiVec {
    double *data;
    size_t len, cap;
} ErhaiVec;

static inline int erhaiVecPush(ErhaiVec *v, double x) {
    if (v->len == v->cap) {
        size_t ncap = v->cap ? v->cap * 2 : 256;
        double *nd = (double *)realloc(v->data, ncap * sizeof(double));
        if (!nd) return -1;
        v->data = nd;
        v->cap = ncap;
    }
    v->data[v->len++] = x;
    return 0;
}

static inline void erhaiVecFree(ErhaiVec *v) {
    free(v->data);
    v->data = NULL;
    v->len = v->cap = 0;
}

typedef struct ErhaiSwapRec {
    uint32_t swap_id;
    uint64_t submit_t;
    int matched;
} ErhaiSwapRec;

typedef struct ErhaiContentRec {
    uint32_t content;
    uint32_t swap_id;
    uint32_t fence;
    uint32_t job_kind;
    uint64_t submit_t;
    uint64_t program_t;
    uint64_t fence_done_t;
    uint64_t flip_req_t;
    uint64_t flip_done_t;
    uint32_t latch_us;
    int has_submit, has_swap_meta, has_queue_to_sync;
    int has_fence_done, has_flip_req, has_flip_done, has_latch_us, executed;
} ErhaiContentRec;

// Analyze decoded GPU and display trace entries into a per-frame latency summary.
// refresh_hz defaults to 120.0 if non-finite, <= 0, or if 2000.0 / refresh_hz is not positive and finite.
// Long frames are intervals strictly > 2 refresh periods.
// Returns 0 on success, -1 on allocation failure.
static inline int erhaiTraceAnalyzeEntries(const ErhaiTraceEntry *gpu, size_t n_gpu, int gpu_wrapped,
                                    const ErhaiTraceEntry *disp, size_t n_disp, int disp_wrapped,
                                    uint32_t numer, uint32_t denom, double refresh_hz,
                                    ErhaiTraceSummary *out) {
    memset(out, 0, sizeof(*out));
    out->gpu_events = n_gpu;
    out->display_events = n_disp;
    out->gpu_present = (gpu != NULL || n_gpu > 0 || gpu_wrapped) ? 1 : 0;
    out->gpu_wrapped = gpu_wrapped ? 1 : 0;
    out->display_wrapped = disp_wrapped ? 1 : 0;
    out->display_capture_complete = !out->display_wrapped;
    out->capture_complete = (!out->gpu_wrapped && !out->display_wrapped);
    double thresh_ms = (refresh_hz > 0.0 && (refresh_hz - refresh_hz) == 0.0) ? (2000.0 / refresh_hz) : 0.0;
    if (!(thresh_ms > 0.0 && (thresh_ms - thresh_ms) == 0.0)) thresh_ms = (2000.0 / 120.0);
    out->long_frame_threshold_ms = thresh_ms;

    ErhaiVec v_prior = {0}, v_tail = {0};
    ErhaiVec v_frame = {0}, v_base_frame = {0}, v_cursor_upd = {0};
    ErhaiVec v_s2p = {0}, v_s2p_wait = {0}, v_s2p_nowait = {0};
    ErhaiVec v_q2sync = {0}, v_q2sync_wait = {0}, v_q2sync_nowait = {0};
    ErhaiVec v_sync_stage = {0}, v_sync_nowait = {0};
    ErhaiVec v_gpu = {0}, v_fwait = {0};
    ErhaiVec v_f2f = {0}, v_flip = {0}, v_latch_us = {0}, v_p2s = {0}, v_s2s = {0}, v_gfreq = {0};
    int oom = 0;

    // Index GPU submits and retires (arrays are sorted by time).
    size_t n_sub = 0, n_ret = 0;
    for (size_t i = 0; i < n_gpu; ++i) {
        if (gpu[i].kind == kErhaiTraceGpuSubmit) ++n_sub;
        else if (gpu[i].kind == kErhaiTraceGpuRetire) {
            ++n_ret;
            if (gpu[i].c) ++out->gpu_retire_polled; else ++out->gpu_retire_irq;
        } else if (gpu[i].kind == kErhaiTraceGpuFreq) {
            if (erhaiVecPush(&v_gfreq, (double)gpu[i].a) != 0) oom = 1;
            if ((gpu[i].c & (1u << 16)) == 0) {
                out->gpu_avg_busy_permille += (double)gpu[i].b;
                ++out->gpu_freq_samples;
            }
        }
    }
    if (out->gpu_freq_samples) out->gpu_avg_busy_permille /= (double)out->gpu_freq_samples;

    // Build compact tables of GPU submits and retires for fence matching.
    typedef struct { uint32_t fence; uint64_t t; } GpuSub;
    typedef struct { uint32_t done, prev; uint64_t t; } GpuRet;
    GpuSub *subs = n_sub ? (GpuSub *)malloc(n_sub * sizeof(GpuSub)) : NULL;
    GpuRet *rets = n_ret ? (GpuRet *)malloc(n_ret * sizeof(GpuRet)) : NULL;
    if (oom || (n_sub && !subs) || (n_ret && !rets)) {
        free(subs); free(rets);
        erhaiVecFree(&v_gfreq);
        memset(out, 0, sizeof(*out));
        return -1;
    }
    size_t si = 0, ri = 0;
    for (size_t i = 0; i < n_gpu; ++i) {
        if (gpu[i].kind == kErhaiTraceGpuSubmit) { subs[si].fence = gpu[i].a; subs[si].t = gpu[i].t; ++si; }
        else if (gpu[i].kind == kErhaiTraceGpuRetire) {
            rets[ri].done = gpu[i].a; rets[ri].prev = gpu[i].b; rets[ri].t = gpu[i].t; ++ri;
        }
    }

    size_t swap_cap = 0, content_cap = 0;
    for (size_t i = 0; i < n_disp; ++i) {
        if (disp[i].kind == kErhaiTraceSwapSubmit) ++swap_cap;
        else if (disp[i].kind == kErhaiTraceSwapProgram) ++content_cap;
    }
    ErhaiSwapRec *swaps = swap_cap ? (ErhaiSwapRec *)calloc(swap_cap, sizeof(ErhaiSwapRec)) : NULL;
    ErhaiContentRec *contents = content_cap ? (ErhaiContentRec *)calloc(content_cap, sizeof(ErhaiContentRec)) : NULL;
    if ((swap_cap && !swaps) || (content_cap && !contents)) {
        free(subs); free(rets); free(swaps); free(contents);
        erhaiVecFree(&v_gfreq);
        memset(out, 0, sizeof(*out));
        return -1;
    }
    size_t swap_count = 0, content_count = 0;

    // Single copy-thread active sync stage: tracked independently of SwapProgram so captures
    // beginning mid-job still measure complete GpuSyncStart -> FenceDone pairs.
    int sync_active = 0;
    uint32_t sync_content = 0;
    uint64_t sync_start_t = 0;
    int sync_will_wait = 0;

    int has_first_shown = 0, has_last_shown = 0, has_last_base = 0, has_last_cursor = 0;
    uint64_t first_shown_t = 0, last_shown_t = 0;
    uint64_t last_base_t = 0, last_cursor_t = 0;
    for (size_t i = 0; i < n_disp && !oom; ++i) {
        const ErhaiTraceEntry *e = &disp[i];
        if (e->kind == kErhaiTraceSwapSubmit) {
            swaps[swap_count].swap_id = e->a;
            swaps[swap_count].submit_t = e->t;
            swaps[swap_count].matched = 0;
            ++swap_count;
        } else if (e->kind == kErhaiTraceSwapProgram) {
            uint64_t sub_t = 0;
            int has_sub = 0;
            // Consume the newest unmatched swap_id submitted at or before program time.
            for (size_t j = swap_count; j > 0; --j) {
                ErhaiSwapRec *sr = &swaps[j - 1];
                if (!sr->matched && sr->swap_id == e->a && sr->submit_t <= e->t) {
                    sub_t = sr->submit_t;
                    has_sub = 1;
                    sr->matched = 1;
                    break;
                }
            }
            ErhaiContentRec *c = &contents[content_count++];
            c->content = e->c;
            c->swap_id = e->a;
            c->fence = e->b;
            c->program_t = e->t;
            if (has_sub) {
                c->submit_t = sub_t;
                c->has_submit = 1;
                if (erhaiVecPush(&v_s2p, erhaiTicksToMs(e->t - sub_t, numer, denom)) != 0) oom = 1;
            }
        } else if (e->kind == kErhaiTraceSwapMeta) {
            ErhaiContentRec *c = NULL;
            if (content_count) {
                ErhaiContentRec *tail = &contents[content_count - 1];
                if (!tail->has_swap_meta && tail->content == e->a && tail->swap_id == e->c) {
                    c = tail;
                } else {
                    for (size_t j = content_count; j > 0; --j) {
                        ErhaiContentRec *cand = &contents[j - 1];
                        if (!cand->has_swap_meta && cand->content == e->a && cand->swap_id == e->c) {
                            c = cand;
                            break;
                        }
                    }
                }
            }
            uint32_t mask = e->b & 0xfu;
            uint32_t jkind = (e->b >> 8) & 0xfu;
            if (mask == 1u) ++out->swap_mask_base_only;
            else if (mask == 2u) {
                ++out->swap_mask_cursor_only;
                if (jkind == 1u) ++out->swap_mask_cursor_only_kcursor;
            } else if (mask == 3u) ++out->swap_mask_mixed;
            else ++out->swap_mask_other;
            if (c) {
                c->job_kind = jkind;
                c->has_swap_meta = 1;
            }
        } else if (e->kind == kErhaiTraceGpuSyncStart || e->kind == kErhaiTraceFenceDone ||
                   e->kind == kErhaiTraceFlipRequest || e->kind == kErhaiTraceFlipDone ||
                   e->kind == kErhaiTraceShown || e->kind == kErhaiTracePresentMeta) {
            ErhaiContentRec *c = NULL;
            for (size_t j = content_count; j > 0; --j) {
                ErhaiContentRec *cand = &contents[j - 1];
                if (cand->content == e->a && (e->a != 0u || (cand->has_swap_meta && cand->job_kind != 0u))) {
                    c = cand;
                    break;
                }
            }
            if (e->kind == kErhaiTraceGpuSyncStart) {
                int will_wait = (e->c & 1u) != 0;
                int is_refresh = (e->c & 4u) != 0;
                sync_active = 1;
                sync_content = e->a;
                sync_start_t = e->t;
                sync_will_wait = will_wait;
                if (c) {
                    c->executed = 1;
                    if (!is_refresh && !c->has_queue_to_sync && e->t >= c->program_t) {
                        c->has_queue_to_sync = 1;
                        double q_ms = erhaiTicksToMs(e->t - c->program_t, numer, denom);
                        if (erhaiVecPush(&v_q2sync, q_ms) != 0) oom = 1;
                        if (erhaiVecPush(will_wait ? &v_q2sync_wait : &v_q2sync_nowait, q_ms) != 0) oom = 1;
                        if (c->has_submit && c->program_t >= c->submit_t) {
                            double s2p_ms = erhaiTicksToMs(c->program_t - c->submit_t, numer, denom);
                            if (erhaiVecPush(will_wait ? &v_s2p_wait : &v_s2p_nowait, s2p_ms) != 0) oom = 1;
                        }
                    }
                }
            } else if (e->kind == kErhaiTraceFenceDone) {
                if (sync_active && sync_content == e->a) {
                    if (e->t >= sync_start_t) {
                        double sync_ms = erhaiTicksToMs(e->t - sync_start_t, numer, denom);
                        if (erhaiVecPush(sync_will_wait ? &v_sync_stage : &v_sync_nowait, sync_ms) != 0) oom = 1;
                    }
                    sync_active = 0;
                }
                if (c) {
                    c->executed = 1;
                    if (!c->has_fence_done && e->t >= c->program_t) {
                        c->fence_done_t = e->t;
                        c->has_fence_done = 1;
                        // A merged DisplayHold can cover the programmed fence with a later one (HoldFenceCover).
                        if (e->b != 0 && (e->c & 5u) == 5u) c->fence = e->b;
                    }
                }
            } else if (e->kind == kErhaiTraceFlipRequest && c) {
                c->flip_req_t = e->t;
                c->has_flip_req = 1;
            } else if (e->kind == kErhaiTraceFlipDone && c) {
                c->flip_done_t = e->t;
                c->has_flip_done = 1;
                if (e->b & (1u << 16)) {
                    c->latch_us = e->c;
                    c->has_latch_us = 1;
                }
            } else if (e->kind == kErhaiTracePresentMeta) {
                if (c) c->executed = 1;
                uint32_t outcome = e->b & 0x7u;
                int req_base = (e->b & (1u << 3)) != 0;
                int req_overlay = (e->b & (1u << 4)) != 0;
                int cursor_only = (e->b & (1u << 5)) != 0;
                int latched = (e->b & (1u << 7)) != 0;
                int copied = (e->b & (1u << 8)) != 0;
                int retry_pres = (e->b & (1u << 9)) != 0;
                int valid_present = (outcome == kErhaiPresentFlipped && latched) ||
                                    (outcome == kErhaiPresentCopied && copied);
                if (valid_present) {
                    int base_proxy = (req_base || retry_pres) &&
                                     (outcome == kErhaiPresentCopied || !cursor_only);
                    int cursor_proxy = req_overlay;
                    if (base_proxy) {
                        ++out->base_presented_frames;
                        if (!has_last_base) {
                            last_base_t = e->t;
                            has_last_base = 1;
                        } else if (e->t >= last_base_t) {
                            if (erhaiVecPush(&v_base_frame, erhaiTicksToMs(e->t - last_base_t, numer, denom)) != 0) oom = 1;
                            last_base_t = e->t;
                        }
                    }
                    if (cursor_proxy) {
                        ++out->cursor_presented_updates;
                        if (!has_last_cursor) {
                            last_cursor_t = e->t;
                            has_last_cursor = 1;
                        } else if (e->t >= last_cursor_t) {
                            if (erhaiVecPush(&v_cursor_upd, erhaiTicksToMs(e->t - last_cursor_t, numer, denom)) != 0) oom = 1;
                            last_cursor_t = e->t;
                        }
                    }
                }
            } else if (e->kind == kErhaiTraceShown) {
                ++out->shown_frames;
                if (e->b) ++out->flipped_frames; else ++out->copied_frames;
                if (!has_first_shown) {
                    first_shown_t = e->t;
                    has_first_shown = 1;
                }
                if (!has_last_shown) {
                    last_shown_t = e->t;
                    has_last_shown = 1;
                } else if (e->t >= last_shown_t) {
                    double dt_ms = erhaiTicksToMs(e->t - last_shown_t, numer, denom);
                    if (erhaiVecPush(&v_frame, dt_ms) != 0) oom = 1;
                    if (dt_ms > out->long_frame_threshold_ms) ++out->long_frames;
                    last_shown_t = e->t;
                }
                if (c) {
                    if (c->has_fence_done && c->fence_done_t >= c->program_t) {
                        if (erhaiVecPush(&v_fwait, erhaiTicksToMs(c->fence_done_t - c->program_t, numer, denom)) != 0) oom = 1;
                    }
                    if (c->has_fence_done && c->has_flip_req && c->flip_req_t >= c->fence_done_t) {
                        if (erhaiVecPush(&v_f2f, erhaiTicksToMs(c->flip_req_t - c->fence_done_t, numer, denom)) != 0) oom = 1;
                    }
                    if (c->has_flip_req && c->has_flip_done && c->flip_done_t >= c->flip_req_t) {
                        if (erhaiVecPush(&v_flip, erhaiTicksToMs(c->flip_done_t - c->flip_req_t, numer, denom)) != 0) oom = 1;
                    }
                    if (c->has_latch_us) {
                        if (erhaiVecPush(&v_latch_us, (double)c->latch_us) != 0) oom = 1;
                    }
                    if (e->t >= c->program_t) {
                        if (erhaiVecPush(&v_p2s, erhaiTicksToMs(e->t - c->program_t, numer, denom)) != 0) oom = 1;
                    }
                    if (c->has_submit && e->t >= c->submit_t) {
                        if (erhaiVecPush(&v_s2s, erhaiTicksToMs(e->t - c->submit_t, numer, denom)) != 0) oom = 1;
                    }
                    if (c->fence != 0 && n_sub && n_ret) {
                        // Match GPU submit for c->fence (latest submit <= shown time) and earliest retire covering it.
                        uint64_t gsub_t = 0;
                        int found_sub = 0;
                        for (size_t s = n_sub; s > 0; --s) {
                            if (subs[s - 1].fence == c->fence && subs[s - 1].t <= e->t) {
                                gsub_t = subs[s - 1].t;
                                found_sub = 1;
                                break;
                            }
                        }
                        if (found_sub) {
                            for (size_t r = 0; r < n_ret; ++r) {
                                const GpuRet *ret = &rets[r];
                                // A830Fence::queuePass reports (prev, done], excluding recovery skips.
                                if (ret->t < gsub_t || (int32_t)(c->fence - ret->prev) <= 0 ||
                                    (int32_t)(ret->done - c->fence) < 0)
                                    continue;
                                if (erhaiVecPush(&v_gpu, erhaiTicksToMs(ret->t - gsub_t, numer, denom)) != 0) oom = 1;
                                // Only an isolated retirement with an observed predecessor has a split point.
                                // NativeAdrenoFenceSeq.h reserves fence zero at rollover.
                                uint32_t next = ret->prev == UINT32_MAX ? 1 : ret->prev + 1;
                                if (r && rets[r - 1].done == ret->prev && ret->done == next) {
                                    uint64_t prior = rets[r - 1].t;
                                    uint64_t split = prior > gsub_t ? prior : gsub_t;
                                    if (erhaiVecPush(&v_prior, erhaiTicksToMs(split - gsub_t, numer, denom)) != 0) oom = 1;
                                    if (erhaiVecPush(&v_tail, erhaiTicksToMs(ret->t - split, numer, denom)) != 0) oom = 1;
                                }
                                break;
                            }
                        }
                    }
                }
            }
        }
    }

    if (!oom) {
        for (size_t i = 0; i < swap_count; ++i) {
            if (!swaps[i].matched) ++out->unmatched_submits;
        }
        // Conservative lower bound for single-slot fSlot displacement: only counts unexecuted
        // non-kNone programs that precede a later executed job within the capture window.
        int seen_later_exec = 0;
        for (size_t i = content_count; i > 0; --i) {
            const ErhaiContentRec *c = &contents[i - 1];
            if (c->executed) {
                seen_later_exec = 1;
            } else if (seen_later_exec && c->has_swap_meta && c->job_kind != 0u) {
                if (c->job_kind == 2u) ++out->superseded_base_swaps;
                else if (c->job_kind == 1u) ++out->superseded_cursor_swaps;
            }
        }

        if (out->shown_frames >= 2 && last_shown_t > first_shown_t) {
            out->duration_s = erhaiTicksToMs(last_shown_t - first_shown_t, numer, denom) / 1000.0;
            if (out->duration_s > 0.0) out->avg_fps = (double)(out->shown_frames - 1) / out->duration_s;
        }
        if (v_frame.len > 0) out->long_frame_pct = 100.0 * (double)out->long_frames / (double)v_frame.len;

        erhaiComputeDist(v_frame.data, v_frame.len, &out->frame_ms);
        erhaiComputeDist(v_base_frame.data, v_base_frame.len, &out->base_frame_ms);
        erhaiComputeDist(v_cursor_upd.data, v_cursor_upd.len, &out->cursor_update_ms);
        erhaiComputeDist(v_s2p.data, v_s2p.len, &out->submit_to_program_ms);
        erhaiComputeDist(v_s2p_wait.data, v_s2p_wait.len, &out->submit_to_program_wait_ms);
        erhaiComputeDist(v_s2p_nowait.data, v_s2p_nowait.len, &out->submit_to_program_nowait_ms);
        erhaiComputeDist(v_q2sync.data, v_q2sync.len, &out->queue_to_sync_ms);
        erhaiComputeDist(v_q2sync_wait.data, v_q2sync_wait.len, &out->queue_to_sync_wait_ms);
        erhaiComputeDist(v_q2sync_nowait.data, v_q2sync_nowait.len, &out->queue_to_sync_nowait_ms);
        erhaiComputeDist(v_sync_stage.data, v_sync_stage.len, &out->gpu_sync_stage_ms);
        erhaiComputeDist(v_sync_nowait.data, v_sync_nowait.len, &out->gpu_sync_nowait_ms);
        erhaiComputeDist(v_gpu.data, v_gpu.len, &out->gpu_render_ms);
        erhaiComputeDist(v_prior.data, v_prior.len, &out->gpu_prior_overlap_ms);
        erhaiComputeDist(v_tail.data, v_tail.len, &out->gpu_final_tail_ms);
        erhaiComputeDist(v_fwait.data, v_fwait.len, &out->fence_wait_ms);
        erhaiComputeDist(v_f2f.data, v_f2f.len, &out->fence_to_flip_ms);
        erhaiComputeDist(v_flip.data, v_flip.len, &out->flip_latch_ms);
        erhaiComputeDist(v_latch_us.data, v_latch_us.len, &out->dpu_latch_us);
        erhaiComputeDist(v_p2s.data, v_p2s.len, &out->program_to_shown_ms);
        erhaiComputeDist(v_s2s.data, v_s2s.len, &out->submit_to_shown_ms);
        erhaiComputeDist(v_gfreq.data, v_gfreq.len, &out->gpu_freq_mhz);
    }

    free(subs); free(rets); free(swaps); free(contents);
    erhaiVecFree(&v_prior); erhaiVecFree(&v_tail);
    erhaiVecFree(&v_frame); erhaiVecFree(&v_base_frame); erhaiVecFree(&v_cursor_upd);
    erhaiVecFree(&v_s2p); erhaiVecFree(&v_s2p_wait); erhaiVecFree(&v_s2p_nowait);
    erhaiVecFree(&v_q2sync); erhaiVecFree(&v_q2sync_wait); erhaiVecFree(&v_q2sync_nowait);
    erhaiVecFree(&v_sync_stage); erhaiVecFree(&v_sync_nowait);
    erhaiVecFree(&v_gpu); erhaiVecFree(&v_fwait);
    erhaiVecFree(&v_f2f); erhaiVecFree(&v_flip); erhaiVecFree(&v_latch_us);
    erhaiVecFree(&v_p2s); erhaiVecFree(&v_s2s); erhaiVecFree(&v_gfreq);
    if (oom) {
        memset(out, 0, sizeof(*out));
        return -1;
    }
    return 0;
}

// Decode and analyze raw display (mandatory) and optional GPU trace buffers.
// Certifies completeness only when each required ring was allocated (capacity > 0),
// stopped (header.on == 0), non-wrapped, and structurally valid with no uncommitted slots.
// Returns 0 on success, -1 on invalid display buffer, -2 on invalid GPU buffer, -3 on analysis OOM.
static inline int erhaiTraceAnalyzeRaw(const uint8_t *gbuf, size_t glen, int gpu_present,
                                       const uint8_t *dbuf, size_t dlen,
                                       double refresh_hz, ErhaiTraceSummary *out) {
    memset(out, 0, sizeof(*out));
    ErhaiTraceHeader dh = {0}, gh = {0};
    ErhaiTraceEntry *de = NULL, *ge = NULL;
    size_t dn = 0, gn = 0;
    int dw = 0, gw = 0;
    if (erhaiTraceDecode(dbuf, dlen, &dh, &de, &dn, &dw) != 0) return -1;
    if (gpu_present) {
        if (erhaiTraceDecode(gbuf, glen, &gh, &ge, &gn, &gw) != 0) {
            free(de);
            return -2;
        }
    }
    uint32_t numer = dh.denom ? dh.numer : (gh.denom ? gh.numer : 1);
    uint32_t denom = dh.denom ? dh.denom : (gh.denom ? gh.denom : 1);
    int rc = erhaiTraceAnalyzeEntries(ge, gn, gw, de, dn, dw, numer, denom, refresh_hz, out);
    free(ge);
    free(de);
    if (rc != 0) return -3;
    out->gpu_present = gpu_present ? 1 : 0;
    out->display_active = dh.on != 0 ? 1 : 0;
    out->gpu_active = (gpu_present && gh.on != 0) ? 1 : 0;
    out->display_capture_complete = (dh.capacity > 0 && !out->display_wrapped && !out->display_active) ? 1 : 0;
    out->capture_complete = (out->display_capture_complete &&
                             (!gpu_present || (gh.capacity > 0 && !out->gpu_wrapped && !out->gpu_active))) ? 1 : 0;
    return 0;
}

static inline void erhaiPrintDistJson(FILE *fp, const char *name, const ErhaiDist *d, int comma) {
    fprintf(fp, "  \"%s\": {\"n\": %zu, \"min\": %.3f, \"p50\": %.3f, \"p95\": %.3f, \"p99\": %.3f, \"max\": %.3f, \"mean\": %.3f}%s\n",
            name, d->n, d->min_v, d->p50, d->p95, d->p99, d->max_v, d->mean, comma ? "," : "");
}

static inline void erhaiPrintTraceSummaryJson(FILE *fp, const ErhaiTraceSummary *s) {
    fprintf(fp, "{\n");
    fprintf(fp, "  \"gpu_events\": %llu, \"gpu_present\": %d, \"gpu_wrapped\": %d, \"gpu_active\": %d,\n",
            (unsigned long long)s->gpu_events, s->gpu_present, s->gpu_wrapped, s->gpu_active);
    fprintf(fp, "  \"display_events\": %llu, \"display_wrapped\": %d, \"display_active\": %d,\n",
            (unsigned long long)s->display_events, s->display_wrapped, s->display_active);
    fprintf(fp, "  \"capture_complete\": %d, \"display_capture_complete\": %d,\n",
            s->capture_complete, s->display_capture_complete);
    fprintf(fp, "  \"duration_s\": %.6f, \"avg_fps\": %.3f,\n", s->duration_s, s->avg_fps);
    fprintf(fp, "  \"shown_frames\": %llu, \"flipped_frames\": %llu, \"copied_frames\": %llu,\n",
            (unsigned long long)s->shown_frames, (unsigned long long)s->flipped_frames, (unsigned long long)s->copied_frames);
    fprintf(fp, "  \"long_frames\": %llu, \"long_frame_pct\": %.3f, \"long_frame_threshold_ms\": %.3f,\n",
            (unsigned long long)s->long_frames, s->long_frame_pct, s->long_frame_threshold_ms);
    fprintf(fp, "  \"gpu_retire_irq\": %llu, \"gpu_retire_polled\": %llu,\n",
            (unsigned long long)s->gpu_retire_irq, (unsigned long long)s->gpu_retire_polled);
    fprintf(fp, "  \"gpu_avg_busy_permille\": %.1f, \"gpu_freq_samples\": %llu,\n",
            s->gpu_avg_busy_permille, (unsigned long long)s->gpu_freq_samples);
    fprintf(fp, "  \"swap_mask_counts\": {\"base_only\": %llu, \"cursor_only\": %llu, \"cursor_only_kcursor\": %llu, \"mixed\": %llu, \"other\": %llu},\n",
            (unsigned long long)s->swap_mask_base_only, (unsigned long long)s->swap_mask_cursor_only,
            (unsigned long long)s->swap_mask_cursor_only_kcursor, (unsigned long long)s->swap_mask_mixed,
            (unsigned long long)s->swap_mask_other);
    fprintf(fp, "  \"unmatched_submits\": %llu, \"superseded_base_swaps\": %llu, \"superseded_cursor_swaps\": %llu,\n",
            (unsigned long long)s->unmatched_submits, (unsigned long long)s->superseded_base_swaps,
            (unsigned long long)s->superseded_cursor_swaps);
    fprintf(fp, "  \"base_presented_frames\": %llu, \"cursor_presented_updates\": %llu,\n",
            (unsigned long long)s->base_presented_frames, (unsigned long long)s->cursor_presented_updates);
    erhaiPrintDistJson(fp, "frame_ms", &s->frame_ms, 1);
    erhaiPrintDistJson(fp, "base_frame_ms", &s->base_frame_ms, 1);
    erhaiPrintDistJson(fp, "cursor_update_ms", &s->cursor_update_ms, 1);
    erhaiPrintDistJson(fp, "submit_to_program_ms", &s->submit_to_program_ms, 1);
    erhaiPrintDistJson(fp, "submit_to_program_wait_ms", &s->submit_to_program_wait_ms, 1);
    erhaiPrintDistJson(fp, "submit_to_program_nowait_ms", &s->submit_to_program_nowait_ms, 1);
    erhaiPrintDistJson(fp, "queue_to_sync_ms", &s->queue_to_sync_ms, 1);
    erhaiPrintDistJson(fp, "queue_to_sync_wait_ms", &s->queue_to_sync_wait_ms, 1);
    erhaiPrintDistJson(fp, "queue_to_sync_nowait_ms", &s->queue_to_sync_nowait_ms, 1);
    erhaiPrintDistJson(fp, "gpu_sync_stage_ms", &s->gpu_sync_stage_ms, 1);
    erhaiPrintDistJson(fp, "gpu_sync_nowait_ms", &s->gpu_sync_nowait_ms, 1);
    erhaiPrintDistJson(fp, "gpu_render_ms", &s->gpu_render_ms, 1);
    erhaiPrintDistJson(fp, "gpu_prior_overlap_ms", &s->gpu_prior_overlap_ms, 1);
    erhaiPrintDistJson(fp, "gpu_final_tail_ms", &s->gpu_final_tail_ms, 1);
    erhaiPrintDistJson(fp, "fence_wait_ms", &s->fence_wait_ms, 1);
    erhaiPrintDistJson(fp, "fence_to_flip_ms", &s->fence_to_flip_ms, 1);
    erhaiPrintDistJson(fp, "flip_latch_ms", &s->flip_latch_ms, 1);
    erhaiPrintDistJson(fp, "dpu_latch_us", &s->dpu_latch_us, 1);
    erhaiPrintDistJson(fp, "program_to_shown_ms", &s->program_to_shown_ms, 1);
    erhaiPrintDistJson(fp, "submit_to_shown_ms", &s->submit_to_shown_ms, 1);
    erhaiPrintDistJson(fp, "gpu_freq_mhz", &s->gpu_freq_mhz, 0);
    fprintf(fp, "}\n");
}

#endif
