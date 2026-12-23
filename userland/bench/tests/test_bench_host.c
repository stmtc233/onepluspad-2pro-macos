// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit tests for FrameTrace ring decoding, wrap-around, fence matching, and per-frame latency decomposition.
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../FrameTraceAnalyze.h"

/* 19.2 MHz ARM generic timer: 1 ms = 19200 ticks, numer=625 denom=12 ns/tick. */
static const uint32_t kNumer = 625;
static const uint32_t kDenom = 12;
static uint64_t ms_to_ticks(double ms) {
    return (uint64_t)(ms * 1e6 * (double)kDenom / (double)kNumer + 0.5);
}

static int approx(double a, double b, double eps) {
    return fabs(a - b) <= eps;
}

static uint8_t *build_ring_blob(uint32_t cap, uint64_t next, const ErhaiTraceEntry *slots, size_t *out_len) {
    size_t sz = sizeof(ErhaiTraceHeader) + (size_t)cap * sizeof(ErhaiTraceEntry);
    uint8_t *buf = (uint8_t *)calloc(1, sz);
    assert(buf != NULL);
    ErhaiTraceHeader h;
    memset(&h, 0, sizeof(h));
    h.magic = ERHAI_TRACE_MAGIC;
    h.version = ERHAI_TRACE_VERSION;
    h.entryBytes = sizeof(ErhaiTraceEntry);
    h.capacity = cap;
    h.on = 0;
    h.numer = kNumer;
    h.denom = kDenom;
    h.next = next;
    h.now = ms_to_ticks(1000.0);
    memcpy(buf, &h, sizeof(h));
    if (cap && slots) memcpy(buf + sizeof(h), slots, (size_t)cap * sizeof(ErhaiTraceEntry));
    *out_len = sz;
    return buf;
}

static void test_pipeline_decomposition(void) {
    /* Construct 4 frames on a 120 Hz display:
     * Frame 1 (content 10, fence 100): shown at t=10.0 ms (submit 2.0, gpu 2.5->5.0, prog 3.0, fdone 5.5, flip 6.0->9.8, latch 3800us)
     * Frame 2 (content 11, fence 101): shown at t=18.3 ms (interval 8.3 ms, normal)
     * Frame 3 (content 12, fence 102): shown at t=38.3 ms (interval 20.0 ms, long frame > 16.667 ms)
     * Frame 4 (content 13, fence 103): shown at t=46.6 ms (interval 8.3 ms, copy fallback shown b=0)
     */
    ErhaiTraceEntry gpu[16];
    memset(gpu, 0, sizeof(gpu));
    size_t gi = 0;
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(2.5), kErhaiTraceGpuSubmit, 100, 42, 0};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(5.0), kErhaiTraceGpuRetire, 100, 99, 0}; /* IRQ */
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(6.0), kErhaiTraceGpuFreq, 900, 600, 5};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(11.0), kErhaiTraceGpuSubmit, 101, 42, 0};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(13.0), kErhaiTraceGpuRetire, 101, 100, 0};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(21.0), kErhaiTraceGpuSubmit, 102, 42, 0};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(33.0), kErhaiTraceGpuRetire, 102, 101, 1}; /* polled */
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(35.0), kErhaiTraceGpuFreq, 1100, 800, 7};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(39.0), kErhaiTraceGpuSubmit, 103, 42, 0};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(41.5), kErhaiTraceGpuRetire, 103, 102, 0};

    ErhaiTraceEntry disp[32];
    memset(disp, 0, sizeof(disp));
    size_t di = 0;
    /* Frame 1 */
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(2.0), kErhaiTraceSwapSubmit, 1, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(3.0), kErhaiTraceSwapProgram, 1, 100, 10};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(5.5), kErhaiTraceFenceDone, 10, 100, 7};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(6.0), kErhaiTraceFlipRequest, 10, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(9.8), kErhaiTraceFlipDone, 10, (1u << 16), 3800};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(10.0), kErhaiTraceShown, 10, 1, 0};
    /* Frame 2 */
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(10.5), kErhaiTraceSwapSubmit, 2, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(11.5), kErhaiTraceSwapProgram, 2, 101, 11};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(13.5), kErhaiTraceFenceDone, 11, 101, 7};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(14.0), kErhaiTraceFlipRequest, 11, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(18.0), kErhaiTraceFlipDone, 11, (1u << 16), 4000};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(18.3), kErhaiTraceShown, 11, 1, 0};
    /* Frame 3 (long frame, 20 ms interval) */
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(20.0), kErhaiTraceSwapSubmit, 3, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(22.0), kErhaiTraceSwapProgram, 3, 102, 12};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(33.5), kErhaiTraceFenceDone, 12, 102, 7};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(34.0), kErhaiTraceFlipRequest, 12, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(38.0), kErhaiTraceFlipDone, 12, (1u << 16), 4000};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(38.3), kErhaiTraceShown, 12, 1, 0};
    /* Frame 4 (copy fallback) */
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(38.5), kErhaiTraceSwapSubmit, 4, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(39.5), kErhaiTraceSwapProgram, 4, 103, 13};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(42.0), kErhaiTraceFenceDone, 13, 103, 7};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(46.6), kErhaiTraceShown, 13, 0, 0};

    size_t glen = 0, dlen = 0;
    uint8_t *gbuf = build_ring_blob(16, gi, gpu, &glen);
    uint8_t *dbuf = build_ring_blob(32, di, disp, &dlen);

    ErhaiTraceHeader gh, dh;
    ErhaiTraceEntry *ge = NULL, *de = NULL;
    size_t gn = 0, dn = 0;
    int gw = 0, dw = 0;
    assert(erhaiTraceDecode(gbuf, glen, &gh, &ge, &gn, &gw) == 0);
    assert(erhaiTraceDecode(dbuf, dlen, &dh, &de, &dn, &dw) == 0);
    assert(gn == gi && dn == di && gw == 0 && dw == 0);

    ErhaiTraceSummary s;
    assert(erhaiTraceAnalyzeEntries(ge, gn, gw, de, dn, dw, dh.numer, dh.denom, 120.0, &s) == 0);
    assert(s.capture_complete == 1 && s.display_capture_complete == 1);
    assert(s.shown_frames == 4);
    assert(s.flipped_frames == 3);
    assert(s.copied_frames == 1);
    assert(s.long_frames == 1);
    assert(approx(s.long_frame_pct, 100.0 / 3.0, 0.05));
    assert(s.frame_ms.n == 3);
    assert(approx(s.frame_ms.min_v, 8.3, 0.05));
    assert(approx(s.frame_ms.max_v, 20.0, 0.05));
    assert(s.gpu_render_ms.n == 4);
    assert(approx(s.gpu_render_ms.min_v, 2.0, 0.05));
    assert(approx(s.gpu_render_ms.max_v, 12.0, 0.05));
    assert(s.submit_to_program_ms.n == 4);
    assert(approx(s.submit_to_program_ms.min_v, 1.0, 0.05));
    assert(approx(s.submit_to_program_ms.max_v, 2.0, 0.05));
    assert(s.flip_latch_ms.n == 3);
    assert(approx(s.flip_latch_ms.min_v, 3.8, 0.05));
    assert(s.dpu_latch_us.n == 3);
    assert(approx(s.dpu_latch_us.min_v, 3800.0, 1.0));
    assert(s.gpu_retire_irq == 3 && s.gpu_retire_polled == 1);
    assert(s.gpu_freq_samples == 2);
    assert(approx(s.gpu_avg_busy_permille, 700.0, 0.1));
    assert(approx(s.gpu_freq_mhz.min_v, 900.0, 0.1) && approx(s.gpu_freq_mhz.max_v, 1100.0, 0.1));

    /* Touch-to-display helper: move_abs at 10.2 ms should match Frame 2 submit (10.5) & shown (18.3). */
    uint64_t shown_abs = 0, submit_abs = 0;
    assert(erhaiTraceFindFirstShown(de, dn, ms_to_ticks(10.2), &shown_abs, &submit_abs) == 1);
    assert(approx(erhaiTicksToMs(submit_abs - ms_to_ticks(10.2), kNumer, kDenom), 0.3, 0.05));
    assert(approx(erhaiTicksToMs(shown_abs - ms_to_ticks(10.2), kNumer, kDenom), 8.1, 0.05));
    /* Move after all frames returns 0. */
    assert(erhaiTraceFindFirstShown(de, dn, ms_to_ticks(50.0), &shown_abs, &submit_abs) == 0);

    free(ge); free(de); free(gbuf); free(dbuf);
}

static void test_ring_wrap_and_fence_wrap(void) {
    /* Capacity 4 ring with next=6 (wrapped twice): oldest entries at indices 2,3, newest at 0,1. */
    ErhaiTraceEntry slots[4];
    slots[2] = (ErhaiTraceEntry){ms_to_ticks(10.0), kErhaiTraceGpuSubmit, 0xfffffffeU, 1, 0};
    slots[3] = (ErhaiTraceEntry){ms_to_ticks(13.0), kErhaiTraceGpuRetire, 0x00000001U, 0xfffffffdU, 0};
    slots[0] = (ErhaiTraceEntry){ms_to_ticks(20.0), kErhaiTraceGpuSubmit, 0x00000002U, 1, 0};
    slots[1] = (ErhaiTraceEntry){ms_to_ticks(24.0), kErhaiTraceGpuRetire, 0x00000002U, 0x00000001U, 0};

    size_t glen = 0;
    uint8_t *gbuf = build_ring_blob(4, 6, slots, &glen);
    ErhaiTraceHeader gh;
    ErhaiTraceEntry *ge = NULL;
    size_t gn = 0;
    int gw = 0;
    assert(erhaiTraceDecode(gbuf, glen, &gh, &ge, &gn, &gw) == 0);
    assert(gw == 1 && gn == 4);
    assert(ge[0].a == 0xfffffffeU && ge[3].a == 0x00000002U);

    ErhaiTraceEntry disp[4];
    disp[0] = (ErhaiTraceEntry){ms_to_ticks(11.0), kErhaiTraceSwapProgram, 1, 0xfffffffeU, 50};
    disp[1] = (ErhaiTraceEntry){ms_to_ticks(15.0), kErhaiTraceShown, 50, 1, 0};
    disp[2] = (ErhaiTraceEntry){ms_to_ticks(21.0), kErhaiTraceSwapProgram, 2, 0x00000002U, 51};
    disp[3] = (ErhaiTraceEntry){ms_to_ticks(25.0), kErhaiTraceShown, 51, 1, 0};

    ErhaiTraceSummary s;
    assert(erhaiTraceAnalyzeEntries(ge, gn, gw, disp, 4, 0, kNumer, kDenom, 120.0, &s) == 0);
    assert(s.gpu_wrapped == 1 && s.display_wrapped == 0);
    assert(s.capture_complete == 0 && s.display_capture_complete == 1);
    assert(s.shown_frames == 2);
    assert(s.gpu_render_ms.n == 2);
    assert(approx(s.gpu_render_ms.min_v, 3.0, 0.05));
    assert(approx(s.gpu_render_ms.max_v, 4.0, 0.05));

    /* Corrupt header rejection */
    gbuf[0] ^= 0xff;
    ErhaiTraceEntry *bad = NULL;
    size_t badn = 0;
    assert(erhaiTraceDecode(gbuf, glen, NULL, &bad, &badn, NULL) != 0);
    assert(bad == NULL && badn == 0);

    free(ge);
    free(gbuf);
}

static void test_fence_known_only_at_fence_done(void) {
    ErhaiTraceEntry gpu[2] = {
        {ms_to_ticks(1.0), kErhaiTraceGpuSubmit, 100, 1, 0},
        {ms_to_ticks(4.0), kErhaiTraceGpuRetire, 100, 99, 0},
    };
    ErhaiTraceEntry disp[3] = {
        {ms_to_ticks(0.5), kErhaiTraceSwapProgram, 1, 0, 10},
        {ms_to_ticks(4.5), kErhaiTraceFenceDone, 10, 100, 7},
        {ms_to_ticks(11.0), kErhaiTraceShown, 10, 1, 0},
    };
    ErhaiTraceSummary s;
    assert(erhaiTraceAnalyzeEntries(gpu, 2, 0, disp, 3, 0, kNumer, kDenom, 120.0, &s) == 0);
    assert(s.shown_frames == 1 && s.gpu_render_ms.n == 1);
    assert(approx(s.gpu_render_ms.mean, 3.0, 0.05));

    disp[1].c = 2; /* waited but not retired: no GPU sample */
    assert(erhaiTraceAnalyzeEntries(gpu, 2, 0, disp, 3, 0, kNumer, kDenom, 120.0, &s) == 0);
    assert(s.gpu_render_ms.n == 0);
}

static void test_display_fence_intervals(void) {
    /* A hold covers the direct fence when jobs merge, including across the reserved zero. */
    ErhaiTraceEntry gpu[] = {
        {ms_to_ticks(1), kErhaiTraceGpuSubmit, UINT32_MAX, 42, 0},
        {ms_to_ticks(2), kErhaiTraceGpuSubmit, 1, 42, 0},
        {ms_to_ticks(6), kErhaiTraceGpuRetire, UINT32_MAX, UINT32_MAX - 1, 0},
        {ms_to_ticks(9), kErhaiTraceGpuRetire, 1, UINT32_MAX, 0},
    };
    ErhaiTraceEntry disp[] = {
        {ms_to_ticks(1), kErhaiTraceSwapProgram, 1, UINT32_MAX, 10},
        {ms_to_ticks(10), kErhaiTraceFenceDone, 10, 1, 7},
        {ms_to_ticks(11), kErhaiTraceShown, 10, 1, 0},
    };
    ErhaiTraceSummary s;
    assert(erhaiTraceAnalyzeEntries(gpu, 4, 0, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_render_ms.n == 1 && approx(s.gpu_render_ms.mean, 7, 0.001));

    assert(s.gpu_prior_overlap_ms.n == 1 && approx(s.gpu_prior_overlap_ms.mean, 4, 0.001));
    assert(s.gpu_final_tail_ms.n == 1 && approx(s.gpu_final_tail_ms.mean, 3, 0.001));

    /* Deferred fence, then the same interval with the predecessor already retired. */
    disp[0].b = 0;
    assert(erhaiTraceAnalyzeEntries(gpu, 4, 0, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_prior_overlap_ms.n == 1 && approx(s.gpu_prior_overlap_ms.mean, 4, 0.001));
    gpu[1].t = ms_to_ticks(7);
    ErhaiTraceEntry idle[] = {gpu[2], gpu[1], gpu[3]};
    assert(erhaiTraceAnalyzeEntries(idle, 3, 0, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_prior_overlap_ms.n == 1 && s.gpu_prior_overlap_ms.mean == 0);
    assert(s.gpu_final_tail_ms.n == 1 && approx(s.gpu_final_tail_ms.mean, 2, 0.001));
    assert(erhaiTraceAnalyzeEntries(idle + 1, 2, 1, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_render_ms.n == 1 && !s.gpu_prior_overlap_ms.n && !s.gpu_final_tail_ms.n);

    gpu[1].t = ms_to_ticks(2);
    gpu[3].a = 2;
    assert(erhaiTraceAnalyzeEntries(gpu, 4, 0, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_render_ms.n == 1 && !s.gpu_prior_overlap_ms.n && !s.gpu_final_tail_ms.n);

    /* Recovery skipped fence 1. The next retirement covers only (1, 2]. */
    disp[0].b = 1;
    gpu[3].b = 1;
    assert(erhaiTraceAnalyzeEntries(gpu, 4, 0, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_render_ms.n == 0);

    /* An unfenced refresh cannot confirm the failed hold's fence. */
    ErhaiTraceEntry retry[] = {disp[0], disp[1], {ms_to_ticks(10.5), kErhaiTraceFenceDone, 10, 0, 9}, disp[2]};
    retry[0].b = 0;
    retry[1].c = 6;
    gpu[3].a = 1;
    gpu[3].b = UINT32_MAX;
    assert(erhaiTraceAnalyzeEntries(gpu, 4, 0, retry, 4, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.shown_frames == 1 && !s.gpu_render_ms.n);
}

static void assert_disjoint_fields(const uint32_t *fields, size_t count, uint32_t expected_union) {
    uint32_t seen = 0;
    for (size_t i = 0; i < count; ++i) {
        assert(fields[i] != 0);
        assert((seen & fields[i]) == 0);
        seen |= fields[i];
    }
    assert(seen == expected_union);
}

static void test_phase0_packers_and_bit_layout(void) {
    /* Verify 24-byte ABI and version 1 compatibility. */
    assert(sizeof(ErhaiTraceEntry) == 24);
    assert(ERHAI_TRACE_VERSION == 1u);

    /* SwapMeta: verify every production field's exact hex bit position, non-overlap, and width masking. */
    const uint32_t swap_fields[] = {
        erhaiPackSwapMeta(0xffu, 0, 0, 0, 0, 0, 0, 0),  /* mask[3:0] = 0x0000000f */
        erhaiPackSwapMeta(0, 0xffu, 0, 0, 0, 0, 0, 0),  /* jobKind[11:8] = 0x00000f00 */
        erhaiPackSwapMeta(0, 0, 1, 0, 0, 0, 0, 0),      /* base[12] = 0x00001000 */
        erhaiPackSwapMeta(0, 0, 0, 1, 0, 0, 0, 0),      /* baseOff[13] = 0x00002000 */
        erhaiPackSwapMeta(0, 0, 0, 0, 1, 0, 0, 0),      /* overlay[14] = 0x00004000 */
        erhaiPackSwapMeta(0, 0, 0, 0, 0, 1, 0, 0),      /* hasHold[16] = 0x00010000 */
        erhaiPackSwapMeta(0, 0, 0, 0, 0, 0, 1, 0),      /* fenced[17] = 0x00020000 */
        erhaiPackSwapMeta(0, 0, 0, 0, 0, 0, 0, 1),      /* layer1SurfaceChanged[18] = 0x00040000 */
    };
    assert(swap_fields[0] == 0x0000000fu);
    assert(swap_fields[1] == 0x00000f00u);
    assert(swap_fields[2] == (1u << 12));
    assert(swap_fields[3] == (1u << 13));
    assert(swap_fields[4] == (1u << 14));
    assert(swap_fields[5] == (1u << 16));
    assert(swap_fields[6] == (1u << 17));
    assert(swap_fields[7] == (1u << 18));
    assert_disjoint_fields(swap_fields, sizeof(swap_fields) / sizeof(swap_fields[0]), 0x00077f0fu);
    assert(erhaiPackSwapMeta(0xffu, 0xffu, 1, 1, 1, 1, 1, 1) == 0x00077f0fu);

    /* GpuSyncStart: verify exact hex bit positions, non-overlap, and width masking. */
    const uint32_t sync_fields[] = {
        erhaiPackGpuSyncStart(1, 0, 0, 0),      /* willWait[0] */
        erhaiPackGpuSyncStart(0, 1, 0, 0),      /* hasHold[1] */
        erhaiPackGpuSyncStart(0, 0, 1, 0),      /* isRefresh[2] */
        erhaiPackGpuSyncStart(0, 0, 0, 0xffu),  /* jobKind[11:8] */
    };
    assert(sync_fields[0] == 0x00000001u);
    assert(sync_fields[1] == 0x00000002u);
    assert(sync_fields[2] == 0x00000004u);
    assert(sync_fields[3] == 0x00000f00u);
    assert_disjoint_fields(sync_fields, sizeof(sync_fields) / sizeof(sync_fields[0]), 0x00000f07u);
    assert(erhaiPackGpuSyncStart(1, 1, 1, 0xffu) == 0x00000f07u);

    /* PresentMeta: verify exact hex bit positions, non-overlap, and width masking. */
    const uint32_t pres_fields[] = {
        erhaiPackPresentMeta(0xffu, 0, 0, 0, 0, 0, 0, 0, 0),      /* outcome[2:0] */
        erhaiPackPresentMeta(0, 1, 0, 0, 0, 0, 0, 0, 0),          /* reqBaseChanged[3] */
        erhaiPackPresentMeta(0, 0, 1, 0, 0, 0, 0, 0, 0),          /* reqOverlayChanged[4] */
        erhaiPackPresentMeta(0, 0, 0, 1, 0, 0, 0, 0, 0),          /* cursorOnlyFlip[5] */
        erhaiPackPresentMeta(0, 0, 0, 0, 1, 0, 0, 0, 0),          /* bootBackDone[6] */
        erhaiPackPresentMeta(0, 0, 0, 0, 0, 1, 0, 0, 0),          /* latched[7] */
        erhaiPackPresentMeta(0, 0, 0, 0, 0, 0, 1, 0, 0),          /* copied[8] */
        erhaiPackPresentMeta(0, 0, 0, 0, 0, 0, 0, 1, 0),          /* retryPresented[9] */
        erhaiPackPresentMeta(0, 0, 0, 0, 0, 0, 0, 0, 0x1ffu),     /* inFlightCount[23:16] */
    };
    assert(pres_fields[0] == 0x00000007u);
    assert(pres_fields[1] == (1u << 3));
    assert(pres_fields[2] == (1u << 4));
    assert(pres_fields[3] == (1u << 5));
    assert(pres_fields[4] == (1u << 6));
    assert(pres_fields[5] == (1u << 7));
    assert(pres_fields[6] == (1u << 8));
    assert(pres_fields[7] == (1u << 9));
    assert(pres_fields[8] == 0x00ff0000u);
    assert_disjoint_fields(pres_fields, sizeof(pres_fields) / sizeof(pres_fields[0]), 0x00ff03ffu);
    assert(erhaiPackPresentMeta(0xffu, 1, 1, 1, 1, 1, 1, 1, 0x1ffu) == 0x00ff03ffu);
}

static void test_phase0_layer_attribution_and_retries(void) {
    /* Construct a stream exercising:
     * 1. 60 fps base flips interleaved with 60/s cursor-only flips -> aggregate frame_ms is ~8.33 ms,
     *    while base_frame_ms stays ~16.67 ms (catches #263 desktop cadence regressions).
     * 2. Base #2 (content 3) merged with cursor #2 (content 4) -> content 3 is superseded; content 4 runs with
     *    reqBaseChanged=1 && reqOverlayChanged=1 and contributes to both base_frame_ms and cursor_update_ms.
     * 3. Cursor #3a (content 5) superseded by cursor #3b (content 6).
     * 4. Reshow (content 7, ReshowNoLatch) and failed bootBack (content 8, Failed with copied=1, bootBackDone=0) excluded.
     * 5. Unfinished base (content 9) followed by successful retryJob (retryPresented=1) counted in base_frame_ms,
     *    while a periodic refresh (retryPresented=0, reqBaseChanged=0) is excluded.
     * 6. Hidden->hidden mask=0x2 with job.kind=kNone (content 0, swapID 10) increments cursor_only but not cursor_only_kcursor.
     * 7. Wait vs no-wait sync & queue_to_sync buckets, unmatched submit (swapID 99), and trailing in-flight base (content 10).
     */
    const uint32_t period_ticks = (uint32_t)ms_to_ticks(8.333);
    ErhaiTraceEntry disp[128];
    size_t n = 0;

    /* Base #1 (content 1, hold-only so SwapProgram.b = 0) at t=10.0 ms (willWait=1, queue_to_sync=1.0, sync_stage=3.0). */
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(1.0), kErhaiTraceSwapSubmit, 1, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(2.0), kErhaiTraceSwapProgram, 1, 0, 1};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(2.0), kErhaiTraceSwapMeta, 1, erhaiPackSwapMeta(1, 2, 1, 0, 0, 1, 0, 0), 1};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(3.0), kErhaiTraceGpuSyncStart, 1, 50, erhaiPackGpuSyncStart(1, 1, 0, 2)};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(6.0), kErhaiTraceFenceDone, 1, 100, 7};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(6.5), kErhaiTraceFlipRequest, 1, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(9.9), kErhaiTraceFlipDone, 1, (1u << 16), 3400};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(10.0), kErhaiTraceShown, 1, 1, period_ticks};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(10.0), kErhaiTracePresentMeta, 1,
                                  erhaiPackPresentMeta(kErhaiPresentFlipped, 1, 0, 0, 0, 1, 0, 0, 1), 0};

    /* Cursor-only #1 (content 2) at t=18.33 ms (no-wait: queue_to_sync=0.2, sync_stage=0.1 ms). */
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(11.0), kErhaiTraceSwapSubmit, 2, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(12.0), kErhaiTraceSwapProgram, 2, 0, 2};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(12.0), kErhaiTraceSwapMeta, 2, erhaiPackSwapMeta(2, 1, 0, 0, 1, 0, 0, 0), 2};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(12.2), kErhaiTraceGpuSyncStart, 2, 0, erhaiPackGpuSyncStart(0, 0, 0, 1)};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(12.3), kErhaiTraceFenceDone, 2, 0, 1};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(12.5), kErhaiTraceFlipRequest, 2, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(18.2), kErhaiTraceFlipDone, 2, (1u << 16), 5700};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(18.33), kErhaiTraceShown, 2, 1, period_ticks};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(18.33), kErhaiTracePresentMeta, 2,
                                  erhaiPackPresentMeta(kErhaiPresentFlipped, 0, 1, 1, 0, 1, 0, 0, 1), 0};

    /* Base #2 (content 3) merged with cursor #2 (content 4) -> content 3 superseded, content 4 presents BOTH at t=26.67 ms. */
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(19.0), kErhaiTraceSwapSubmit, 3, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(20.0), kErhaiTraceSwapProgram, 3, 101, 3};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(20.0), kErhaiTraceSwapMeta, 3, erhaiPackSwapMeta(1, 2, 1, 0, 0, 0, 1, 0), 3};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(20.5), kErhaiTraceSwapSubmit, 4, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(21.0), kErhaiTraceSwapProgram, 4, 0, 4};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(21.0), kErhaiTraceSwapMeta, 4, erhaiPackSwapMeta(2, 1, 0, 0, 1, 0, 0, 1), 4};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(22.0), kErhaiTraceGpuSyncStart, 4, 101, erhaiPackGpuSyncStart(1, 0, 0, 2)};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(24.0), kErhaiTraceFenceDone, 4, 101, 7};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(24.2), kErhaiTraceFlipRequest, 4, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(26.6), kErhaiTraceFlipDone, 4, (1u << 16), 2400};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(26.67), kErhaiTraceShown, 4, 1, period_ticks};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(26.67), kErhaiTracePresentMeta, 4,
                                  erhaiPackPresentMeta(kErhaiPresentFlipped, 1, 1, 0, 0, 1, 0, 0, 2), 0};

    /* Cursor #3a (content 5, superseded) followed by cursor #3b (content 6) shown at t=35.0 ms. */
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(28.0), kErhaiTraceSwapSubmit, 5, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(28.5), kErhaiTraceSwapProgram, 5, 0, 5};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(28.5), kErhaiTraceSwapMeta, 5, erhaiPackSwapMeta(2, 1, 0, 0, 1, 0, 0, 0), 5};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(29.0), kErhaiTraceSwapSubmit, 6, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(29.5), kErhaiTraceSwapProgram, 6, 0, 6};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(29.5), kErhaiTraceSwapMeta, 6, erhaiPackSwapMeta(2, 1, 0, 0, 1, 0, 0, 0), 6};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(30.0), kErhaiTraceGpuSyncStart, 6, 0, erhaiPackGpuSyncStart(0, 0, 0, 1)};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(30.2), kErhaiTraceFenceDone, 6, 0, 1};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(30.4), kErhaiTraceFlipRequest, 6, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(34.9), kErhaiTraceFlipDone, 6, (1u << 16), 4500};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(35.0), kErhaiTraceShown, 6, 1, period_ticks};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(35.0), kErhaiTracePresentMeta, 6,
                                  erhaiPackPresentMeta(kErhaiPresentFlipped, 0, 1, 1, 0, 1, 0, 0, 1), 0};

    /* Reshow (content 7, no latch: FlipRequest + FlipDone latched=0) and failed bootBack (content 8, copied=1, outcome=Failed) must NOT count. */
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(36.0), kErhaiTraceSwapProgram, 7, 0, 7};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(36.0), kErhaiTraceSwapMeta, 7, erhaiPackSwapMeta(1, 2, 1, 0, 0, 0, 0, 0), 7};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(36.1), kErhaiTraceGpuSyncStart, 7, 0, erhaiPackGpuSyncStart(0, 0, 0, 2)};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(36.2), kErhaiTraceFenceDone, 7, 0, 1};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(36.3), kErhaiTraceFlipRequest, 7, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(36.4), kErhaiTraceFlipDone, 7, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(36.5), kErhaiTracePresentMeta, 7,
                                  erhaiPackPresentMeta(kErhaiPresentReshowNoLatch, 1, 0, 0, 0, 0, 0, 0, 1), 0};

    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(37.0), kErhaiTraceSwapProgram, 8, 0, 8};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(37.0), kErhaiTraceSwapMeta, 8, erhaiPackSwapMeta(1, 2, 1, 0, 0, 0, 0, 0), 8};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(37.1), kErhaiTraceGpuSyncStart, 8, 0, erhaiPackGpuSyncStart(0, 0, 0, 2)};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(37.2), kErhaiTraceFenceDone, 8, 0, 1};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(38.0), kErhaiTracePresentMeta, 8,
                                  erhaiPackPresentMeta(kErhaiPresentFailed, 1, 0, 0, 0, 0, 1, 0, 1), 10};

    /* Unfinished base (content 9) at t=40.0 ms -> retried successfully via retryJob (retryPresented=1) at t=43.33 ms,
     * followed by a periodic refresh (retryPresented=0, reqBaseChanged=0) at t=45.0 ms (must NOT count). */
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(39.0), kErhaiTraceSwapProgram, 9, 102, 9};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(39.0), kErhaiTraceSwapMeta, 9, erhaiPackSwapMeta(3, 2, 1, 0, 1, 0, 1, 0), 9};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(39.5), kErhaiTraceGpuSyncStart, 9, 102, erhaiPackGpuSyncStart(1, 0, 0, 2)};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(40.0), kErhaiTraceFenceDone, 9, 102, 6}; /* waited, not retired */
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(40.1), kErhaiTraceUnfinished, 9, 102, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(40.1), kErhaiTracePresentMeta, 9,
                                  erhaiPackPresentMeta(kErhaiPresentUnfinished, 1, 1, 0, 0, 0, 0, 0, 1), ERHAI_TRACE_NO_FLIP_RESULT};
    /* Retry refresh succeeds */
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(42.0), kErhaiTraceGpuSyncStart, 9, 0, erhaiPackGpuSyncStart(0, 0, 1, 2)};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(42.1), kErhaiTraceFenceDone, 9, 0, 9};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(43.33), kErhaiTraceShown, 9, 0, period_ticks};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(43.33), kErhaiTracePresentMeta, 9,
                                  erhaiPackPresentMeta(kErhaiPresentCopied, 0, 0, 0, 0, 0, 1, 1, 0), ERHAI_TRACE_NO_FLIP_RESULT};
    /* Periodic refresh (same content, retryPresented=0) */
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(44.5), kErhaiTraceGpuSyncStart, 9, 0, erhaiPackGpuSyncStart(0, 0, 1, 2)};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(44.6), kErhaiTraceFenceDone, 9, 0, 9};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(45.0), kErhaiTracePresentMeta, 9,
                                  erhaiPackPresentMeta(kErhaiPresentCopied, 0, 0, 0, 0, 0, 1, 0, 0), ERHAI_TRACE_NO_FLIP_RESULT};

    /* Hidden->hidden cursor no-op (mask=0x2, job_kind=kNone=0, content=0) + unmatched submit (swapID=99) + trailing in-flight base (content=10). */
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(46.0), kErhaiTraceSwapSubmit, 99, 0, 0}; /* unmatched */
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(46.5), kErhaiTraceSwapProgram, 10, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(46.5), kErhaiTraceSwapMeta, 0, erhaiPackSwapMeta(2, 0, 0, 0, 0, 0, 0, 0), 10};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(47.0), kErhaiTraceSwapProgram, 11, 103, 10};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(47.0), kErhaiTraceSwapMeta, 10, erhaiPackSwapMeta(1, 2, 1, 0, 0, 0, 1, 0), 11};

    /* Pass through raw ring decoding to also verify equal-timestamp writer-order preservation. */
    size_t dlen = 0;
    uint8_t *dbuf = build_ring_blob(128, n, disp, &dlen);
    ErhaiTraceHeader dh;
    ErhaiTraceEntry *de = NULL;
    size_t dn = 0;
    int dw = 0;
    assert(erhaiTraceDecode(dbuf, dlen, &dh, &de, &dn, &dw) == 0);
    assert(dn == n && dw == 0);

    ErhaiTraceSummary s;
    assert(erhaiTraceAnalyzeEntries(NULL, 0, 0, de, dn, dw, dh.numer, dh.denom, 120.0, &s) == 0);
    assert(s.capture_complete == 1 && s.display_capture_complete == 1);

    /* Aggregate shown_frames = 5 (contents 1, 2, 4, 6, 9), all spaced ~8.33 ms apart (~120 fps aggregate). */
    assert(s.shown_frames == 5);
    assert(s.frame_ms.n == 4 && approx(s.frame_ms.mean, 8.33, 0.05));

    /* Layer-separated proxy metrics: base presented 3 times (10.0, 26.67, 43.33 -> 2 intervals of ~16.67 ms = 60 fps!),
     * cursor presented 3 times (18.33, 26.67, 35.0 -> 2 intervals of ~8.33 ms). */
    assert(s.base_presented_frames == 3);
    assert(s.base_frame_ms.n == 2 && approx(s.base_frame_ms.min_v, 16.67, 0.05) && approx(s.base_frame_ms.max_v, 16.67, 0.05));
    assert(s.cursor_presented_updates == 3);
    assert(s.cursor_update_ms.n == 2 && approx(s.cursor_update_ms.min_v, 8.33, 0.05) && approx(s.cursor_update_ms.max_v, 8.34, 0.05));

    /* Swap mask counts: base_only=5 (1,3,7,8,11), cursor_only=5 (2,4,5,6,10), cursor_only_kcursor=4 (excludes kNone 10), mixed=1 (9). */
    assert(s.swap_mask_base_only == 5);
    assert(s.swap_mask_cursor_only == 5);
    assert(s.swap_mask_cursor_only_kcursor == 4);
    assert(s.swap_mask_mixed == 1);
    assert(s.swap_mask_other == 0);

    /* All 6 matched submits (swapIDs 1..6, including superseded 3 & 5) contribute to aggregate submit_to_program_ms!
     * Executed matched submits split by first non-refresh GpuSyncStart willWait: wait=2 (contents 1, 4), nowait=2 (contents 2, 6). */
    assert(s.submit_to_program_ms.n == 6);
    assert(s.submit_to_program_wait_ms.n == 2 && approx(s.submit_to_program_wait_ms.min_v, 0.5, 0.02) && approx(s.submit_to_program_wait_ms.max_v, 1.0, 0.02));
    assert(s.submit_to_program_nowait_ms.n == 2 && approx(s.submit_to_program_nowait_ms.min_v, 0.5, 0.02) && approx(s.submit_to_program_nowait_ms.max_v, 1.0, 0.02));
    assert(s.superseded_base_swaps == 1);
    assert(s.superseded_cursor_swaps == 1);
    assert(s.unmatched_submits == 1);

    /* Sync stage buckets: willWait=1 jobs are contents 1 (3.0 ms), 4 (2.0 ms), 9 (0.5 ms, even though Unfinished!) -> n=3.
     * No-wait jobs: contents 2 (0.1), 6 (0.2), 7 (0.1), 8 (0.1), 9 retry (0.1), 9 periodic (0.1) -> n=6. */
    assert(s.gpu_sync_stage_ms.n == 3 && approx(s.gpu_sync_stage_ms.min_v, 0.5, 0.02) && approx(s.gpu_sync_stage_ms.max_v, 3.0, 0.02));
    assert(s.gpu_sync_nowait_ms.n == 6 && approx(s.gpu_sync_nowait_ms.min_v, 0.1, 0.02) && approx(s.gpu_sync_nowait_ms.max_v, 0.2, 0.02));
    /* queue_to_sync_ms covers all 7 non-refresh executed jobs: 3 wait (1, 4, 9) + 4 no-wait (2, 6, 7, 8). */
    assert(s.queue_to_sync_ms.n == 7);
    assert(s.queue_to_sync_wait_ms.n == 3 && approx(s.queue_to_sync_wait_ms.min_v, 0.5, 0.02) && approx(s.queue_to_sync_wait_ms.max_v, 1.0, 0.02));
    assert(s.queue_to_sync_nowait_ms.n == 4 && approx(s.queue_to_sync_nowait_ms.min_v, 0.1, 0.02) && approx(s.queue_to_sync_nowait_ms.max_v, 0.5, 0.02));

    /* Populated JSON serialization sanity check (exact counts and keys for populated summary). */
    FILE *jfp = tmpfile();
    assert(jfp != NULL);
    erhaiPrintTraceSummaryJson(jfp, &s);
    assert(fseek(jfp, 0, SEEK_END) == 0);
    long jsz = ftell(jfp);
    assert(jsz > 400);
    rewind(jfp);
    char *jbuf = (char *)calloc(1, (size_t)jsz + 1);
    assert(jbuf != NULL);
    assert(fread(jbuf, 1, (size_t)jsz, jfp) == (size_t)jsz);
    fclose(jfp);
    assert(strstr(jbuf, "\"swap_mask_counts\": {\"base_only\": 5, \"cursor_only\": 5, \"cursor_only_kcursor\": 4, \"mixed\": 1, \"other\": 0}") != NULL);
    assert(strstr(jbuf, "\"base_presented_frames\": 3, \"cursor_presented_updates\": 3") != NULL);
    assert(strstr(jbuf, "\"submit_to_program_ms\": {\"n\": 6,") != NULL);
    assert(strstr(jbuf, "\"submit_to_program_wait_ms\": {\"n\": 2,") != NULL);
    assert(strstr(jbuf, "\"submit_to_program_nowait_ms\": {\"n\": 2,") != NULL);
    assert(strstr(jbuf, "\"queue_to_sync_wait_ms\": {\"n\": 3,") != NULL);
    assert(strstr(jbuf, "\"queue_to_sync_nowait_ms\": {\"n\": 4,") != NULL);
    free(jbuf);

    free(de);
    free(dbuf);
}

static void test_dynamic_tables_and_wrap_decoding(void) {
    /* Verify >64 delayed SwapSubmits and >64 SwapPrograms with interleaved cursors never evict correlation entries,
     * and that ALL 80 matched programs contribute to submit_to_program_ms (no Shown selection bias). */
    const size_t kDelayed = 80;
    const uint32_t period_ticks = (uint32_t)ms_to_ticks(8.333);
    size_t cap = kDelayed * 8 + 32;
    ErhaiTraceEntry *disp = (ErhaiTraceEntry *)calloc(cap, sizeof(ErhaiTraceEntry));
    assert(disp != NULL);
    size_t n = 0;

    for (size_t i = 0; i < kDelayed; ++i) {
        disp[n++] = (ErhaiTraceEntry){ms_to_ticks(1.0 + (double)i * 0.1), kErhaiTraceSwapSubmit, (uint32_t)(i + 1), 0, 0};
    }
    for (size_t i = 0; i < kDelayed; ++i) {
        uint32_t id = (uint32_t)(i + 1);
        uint32_t mask = i == 0 ? 1u : 2u;
        uint32_t kind = i == 0 ? 2u : 1u;
        uint32_t fence = i == 0 ? 100u : 0u;
        disp[n++] = (ErhaiTraceEntry){ms_to_ticks(20.0 + (double)i * 0.1), kErhaiTraceSwapProgram, id, fence, id};
        disp[n++] = (ErhaiTraceEntry){ms_to_ticks(20.0 + (double)i * 0.1), kErhaiTraceSwapMeta, id,
                                      erhaiPackSwapMeta(mask, kind, i == 0, 0, i != 0, 0, i == 0, 0), id};
    }
    /* Base #1 (content 1, 79 slots behind tail of contents, fenced=100) finishes and flips -> proves dynamic contents table! */
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(50.0), kErhaiTraceGpuSyncStart, 1, 100, erhaiPackGpuSyncStart(1, 0, 0, 2)};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(52.0), kErhaiTraceFenceDone, 1, 100, 7};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(52.2), kErhaiTraceFlipRequest, 1, 0, 0};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(52.9), kErhaiTraceFlipDone, 1, (1u << 16), 700};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(53.0), kErhaiTraceShown, 1, 1, period_ticks};
    disp[n++] = (ErhaiTraceEntry){ms_to_ticks(53.0), kErhaiTracePresentMeta, 1,
                                  erhaiPackPresentMeta(kErhaiPresentFlipped, 1, 0, 0, 0, 1, 0, 0, 1), 0};

    ErhaiTraceSummary s;
    assert(erhaiTraceAnalyzeEntries(NULL, 0, 0, disp, n, 0, kNumer, kDenom, 120.0, &s) == 0);
    assert(s.capture_complete == 1 && s.display_capture_complete == 1);
    assert(s.unmatched_submits == 0);
    assert(s.submit_to_program_ms.n == kDelayed && approx(s.submit_to_program_ms.mean, 19.0, 0.05));
    assert(s.submit_to_program_wait_ms.n == 1 && approx(s.submit_to_program_wait_ms.mean, 19.0, 0.05));
    assert(s.submit_to_program_nowait_ms.n == 0);
    assert(s.queue_to_sync_ms.n == 1 && approx(s.queue_to_sync_ms.mean, 30.0, 0.05));
    assert(s.gpu_sync_stage_ms.n == 1 && approx(s.gpu_sync_stage_ms.mean, 2.0, 0.05));
    assert(s.base_presented_frames == 1 && s.cursor_presented_updates == 0);

    /* Real raw-ring wrap decoding: capacity 4 with next=5 marks display_wrapped=1 -> capture_complete=0. */
    ErhaiTraceEntry wrap_slots[4];
    wrap_slots[1] = (ErhaiTraceEntry){ms_to_ticks(1.0), kErhaiTraceSwapProgram, 1, 0, 1};
    wrap_slots[2] = (ErhaiTraceEntry){ms_to_ticks(1.0), kErhaiTraceSwapMeta, 1, erhaiPackSwapMeta(1, 2, 1, 0, 0, 0, 0, 0), 1};
    wrap_slots[3] = (ErhaiTraceEntry){ms_to_ticks(2.0), kErhaiTraceShown, 1, 1, period_ticks};
    wrap_slots[0] = (ErhaiTraceEntry){ms_to_ticks(2.0), kErhaiTracePresentMeta, 1,
                                      erhaiPackPresentMeta(kErhaiPresentFlipped, 1, 0, 0, 0, 1, 0, 0, 1), 0};
    size_t dlen = 0;
    uint8_t *dbuf = build_ring_blob(4, 5, wrap_slots, &dlen);
    ErhaiTraceHeader dh;
    ErhaiTraceEntry *de = NULL;
    size_t dn = 0;
    int dw = 0;
    assert(erhaiTraceDecode(dbuf, dlen, &dh, &de, &dn, &dw) == 0);
    assert(dw == 1 && dn == 4);
    assert(erhaiTraceAnalyzeEntries(NULL, 0, 0, de, dn, dw, dh.numer, dh.denom, 120.0, &s) == 0);
    assert(s.display_wrapped == 1 && s.gpu_wrapped == 0);
    assert(s.capture_complete == 0 && s.display_capture_complete == 0);

    free(de);
    free(dbuf);
    free(disp);
}

static void test_phase0_edge_cases_and_json(void) {
    /* 1. Duplicate swapIDs: each SwapSubmit is consumed at most once. */
    ErhaiTraceEntry dup_disp[] = {
        {ms_to_ticks(1.0), kErhaiTraceSwapSubmit, 7, 0, 0},
        {ms_to_ticks(2.0), kErhaiTraceSwapSubmit, 7, 0, 0},
        {ms_to_ticks(3.0), kErhaiTraceSwapProgram, 7, 0, 10},
        {ms_to_ticks(4.0), kErhaiTraceSwapProgram, 7, 0, 11},
    };
    ErhaiTraceSummary s;
    assert(erhaiTraceAnalyzeEntries(NULL, 0, 0, dup_disp, 4, 0, kNumer, kDenom, 120.0, &s) == 0);
    assert(s.unmatched_submits == 0);
    assert(s.submit_to_program_ms.n == 2);
    assert(approx(s.submit_to_program_ms.min_v, 1.0, 0.02) && approx(s.submit_to_program_ms.max_v, 3.0, 0.02));

    /* 2. Upper layer masks (0x7, 0xb, 0xf) classify as swap_mask_other (not mixed). */
    ErhaiTraceEntry mask_disp[] = {
        {ms_to_ticks(1.0), kErhaiTraceSwapMeta, 1, erhaiPackSwapMeta(0x7u, 2, 1, 0, 1, 0, 0, 0), 1},
        {ms_to_ticks(2.0), kErhaiTraceSwapMeta, 2, erhaiPackSwapMeta(0xbu, 2, 1, 0, 1, 0, 0, 0), 2},
        {ms_to_ticks(3.0), kErhaiTraceSwapMeta, 3, erhaiPackSwapMeta(0xfu, 2, 1, 0, 1, 0, 0, 0), 3},
        {ms_to_ticks(4.0), kErhaiTraceSwapMeta, 4, erhaiPackSwapMeta(0x3u, 2, 1, 0, 1, 0, 0, 0), 4},
    };
    assert(erhaiTraceAnalyzeEntries(NULL, 0, 0, mask_disp, 4, 0, kNumer, kDenom, 120.0, &s) == 0);
    assert(s.swap_mask_mixed == 1 && s.swap_mask_other == 3);

    /* 3. Standalone GpuSyncStart -> FenceDone without SwapProgram, plus backwards FenceDone clearing active sync. */
    ErhaiTraceEntry sync_disp[] = {
        {ms_to_ticks(10.0), kErhaiTraceGpuSyncStart, 50, 99, erhaiPackGpuSyncStart(1, 1, 0, 2)},
        {ms_to_ticks(13.5), kErhaiTraceFenceDone, 50, 99, 7},
        {ms_to_ticks(15.0), kErhaiTraceGpuSyncStart, 51, 0, erhaiPackGpuSyncStart(0, 0, 0, 1)},
        {ms_to_ticks(15.2), kErhaiTraceFenceDone, 51, 0, 1},
        /* Backwards FenceDone must clear active sync so a later FenceDone with same content doesn't borrow start=20.0. */
        {ms_to_ticks(20.0), kErhaiTraceGpuSyncStart, 52, 100, erhaiPackGpuSyncStart(1, 0, 0, 2)},
        {ms_to_ticks(19.0), kErhaiTraceFenceDone, 52, 100, 7},
        {ms_to_ticks(25.0), kErhaiTraceFenceDone, 52, 100, 7},
    };
    assert(erhaiTraceAnalyzeEntries(NULL, 0, 0, sync_disp, 7, 0, kNumer, kDenom, 120.0, &s) == 0);
    assert(s.gpu_sync_stage_ms.n == 1 && approx(s.gpu_sync_stage_ms.mean, 3.5, 0.02));
    assert(s.gpu_sync_nowait_ms.n == 1 && approx(s.gpu_sync_nowait_ms.mean, 0.2, 0.02));

    /* 4. Negative control: retry_pres=1 with cursorOnlyFlip=1 on Flipped must NOT count in base_frame_ms;
     *    ordinary joint copy (Copied, req_base=1, req_overlay=1, copied=1) counts in both;
     *    t=0 first presentation and timestamp regression (10, 8, 12 -> delta=2, not 4) handled accurately. */
    ErhaiTraceEntry pres_disp[] = {
        /* t=0: joint copy #1 -> base #1 & cursor #1 */
        {0, kErhaiTracePresentMeta, 1, erhaiPackPresentMeta(kErhaiPresentCopied, 1, 1, 0, 0, 0, 1, 0, 1), ERHAI_TRACE_NO_FLIP_RESULT},
        /* t=10: joint copy #2 -> base interval 10 ms, cursor interval 10 ms */
        {ms_to_ticks(10.0), kErhaiTracePresentMeta, 2, erhaiPackPresentMeta(kErhaiPresentCopied, 1, 1, 0, 0, 0, 1, 0, 1), ERHAI_TRACE_NO_FLIP_RESULT},
        /* t=8 (regression!): must NOT shift last_base_t backward to 8 */
        {ms_to_ticks(8.0), kErhaiTracePresentMeta, 3, erhaiPackPresentMeta(kErhaiPresentFlipped, 1, 0, 0, 0, 1, 0, 0, 1), 0},
        /* t=12: base interval must be 12 - 10 = 2 ms (NOT 12 - 8 = 4 ms) */
        {ms_to_ticks(12.0), kErhaiTracePresentMeta, 4, erhaiPackPresentMeta(kErhaiPresentFlipped, 1, 0, 0, 0, 1, 0, 0, 1), 0},
        /* Negative control: retry_pres=1 + cursorOnlyFlip=1 + Flipped -> NOT base_proxy */
        {ms_to_ticks(20.0), kErhaiTracePresentMeta, 5, erhaiPackPresentMeta(kErhaiPresentFlipped, 0, 1, 1, 0, 1, 0, 1, 1), 0},
    };
    assert(erhaiTraceAnalyzeEntries(NULL, 0, 0, pres_disp, 5, 0, kNumer, kDenom, 120.0, &s) == 0);
    assert(s.base_presented_frames == 4);
    assert(s.base_frame_ms.n == 2 && approx(s.base_frame_ms.min_v, 2.0, 0.02) && approx(s.base_frame_ms.max_v, 10.0, 0.02));
    assert(s.cursor_presented_updates == 3);
    assert(s.cursor_update_ms.n == 2 && approx(s.cursor_update_ms.min_v, 10.0, 0.02) && approx(s.cursor_update_ms.max_v, 10.0, 0.02));

    /* 5. 32-bit content rollover to 0 with job_kind=kFull(2) is still counted as superseded (unlike kNone=0). */
    ErhaiTraceEntry zero_disp[] = {
        {ms_to_ticks(1.0), kErhaiTraceSwapProgram, 1, 0, 0},
        {ms_to_ticks(1.0), kErhaiTraceSwapMeta, 0, erhaiPackSwapMeta(1, 2, 1, 0, 0, 0, 0, 0), 1}, /* rolled-over base */
        {ms_to_ticks(2.0), kErhaiTraceSwapProgram, 2, 0, 0},
        {ms_to_ticks(2.0), kErhaiTraceSwapMeta, 0, erhaiPackSwapMeta(2, 0, 0, 0, 0, 0, 0, 0), 2}, /* hidden kNone */
        {ms_to_ticks(3.0), kErhaiTraceSwapProgram, 3, 0, 1},
        {ms_to_ticks(3.0), kErhaiTraceSwapMeta, 1, erhaiPackSwapMeta(1, 2, 1, 0, 0, 0, 0, 0), 3},
        {ms_to_ticks(4.0), kErhaiTraceGpuSyncStart, 1, 0, erhaiPackGpuSyncStart(0, 0, 0, 2)},
    };
    assert(erhaiTraceAnalyzeEntries(NULL, 0, 0, zero_disp, 7, 0, kNumer, kDenom, 120.0, &s) == 0);
    assert(s.superseded_base_swaps == 1 && s.superseded_cursor_swaps == 0);

    /* 6. Raw-capture completeness gate & extreme finite refresh_hz without arbitrary clamping. */
    /* 6a. Zero-length display file or zero-length supplied GPU file must be rejected. */
    assert(erhaiTraceAnalyzeRaw(NULL, 0, 0, NULL, 0, 120.0, &s) == -1);
    size_t ok_len = 0;
    ErhaiTraceEntry one_slot[4];
    memset(one_slot, 0, sizeof(one_slot));
    one_slot[0] = (ErhaiTraceEntry){ms_to_ticks(1.0), kErhaiTraceSwapSubmit, 1, 0, 0};
    uint8_t *ok_buf = build_ring_blob(4, 1, one_slot, &ok_len);
    assert(erhaiTraceAnalyzeRaw(NULL, 0, 1, ok_buf, ok_len, 120.0, &s) == -2);

    /* 6b. Live ring (header.on == 1) must NOT be certified complete. */
    uint8_t *live_buf = build_ring_blob(4, 1, one_slot, &ok_len);
    ErhaiTraceHeader lh;
    memcpy(&lh, live_buf, sizeof(lh));
    lh.on = 1;
    memcpy(live_buf, &lh, sizeof(lh));
    assert(erhaiTraceAnalyzeRaw(NULL, 0, 0, live_buf, ok_len, 120.0, &s) == 0);
    assert(s.display_active == 1 && s.display_capture_complete == 0 && s.capture_complete == 0);

    /* 6c. Advertised written slot with kind==0 (uncommitted write) must be rejected (-5 -> raw -1). */
    ErhaiTraceEntry zero_slot[4];
    memset(zero_slot, 0, sizeof(zero_slot));
    size_t zlen = 0;
    uint8_t *zbuf = build_ring_blob(4, 1, zero_slot, &zlen);
    assert(erhaiTraceAnalyzeRaw(NULL, 0, 0, zbuf, zlen, 120.0, &s) == -1);

    /* 6d. Impossible capacity=0, next=1 rejected; truncated capacity=1, next=0 header-only rejected. */
    size_t bad_len = 0;
    uint8_t *cap0_next1 = build_ring_blob(0, 1, NULL, &bad_len);
    assert(erhaiTraceAnalyzeRaw(NULL, 0, 0, cap0_next1, bad_len, 120.0, &s) == -1);
    uint8_t *trunc_hdr = build_ring_blob(1, 0, NULL, &bad_len);
    assert(erhaiTraceAnalyzeRaw(NULL, 0, 0, trunc_hdr, sizeof(ErhaiTraceHeader), 120.0, &s) == -1);

    /* 6e. Unallocated ring (capacity=0, next=0) decodes cleanly but is NOT certified complete,
     *     whereas an allocated, stopped, empty ring (capacity=4, next=0) IS certified complete. */
    uint8_t *unalloc = build_ring_blob(0, 0, NULL, &bad_len);
    assert(erhaiTraceAnalyzeRaw(NULL, 0, 0, unalloc, bad_len, 120.0, &s) == 0);
    assert(s.display_capture_complete == 0 && s.capture_complete == 0);
    uint8_t *empty_valid = build_ring_blob(4, 0, zero_slot, &zlen);
    assert(erhaiTraceAnalyzeRaw(NULL, 0, 0, empty_valid, zlen, 120.0, &s) == 0);
    assert(s.display_capture_complete == 1 && s.capture_complete == 1);

    /* 6f. Positive finite extreme refresh_hz values are preserved; non-finite / <=0 / overflow fall back to 120 Hz. */
    assert(erhaiTraceAnalyzeEntries(NULL, 0, 0, NULL, 0, 0, kNumer, kDenom, 0.0005, &s) == 0);
    assert(approx(s.long_frame_threshold_ms, 2000.0 / 0.0005, 0.01));
    assert(erhaiTraceAnalyzeEntries(NULL, 0, 0, NULL, 0, 0, kNumer, kDenom, 1000001.0, &s) == 0);
    assert(approx(s.long_frame_threshold_ms, 2000.0 / 1000001.0, 1e-9));

    const double bad_hz[] = {NAN, INFINITY, -INFINITY, 0.0, -60.0, 1e-308};
    for (size_t i = 0; i < sizeof(bad_hz) / sizeof(bad_hz[0]); ++i) {
        ErhaiTraceSummary js;
        assert(erhaiTraceAnalyzeEntries(NULL, 0, 0, NULL, 0, 0, kNumer, kDenom, bad_hz[i], &js) == 0);
        assert(isfinite(js.long_frame_threshold_ms) && approx(js.long_frame_threshold_ms, 2000.0 / 120.0, 0.001));
        FILE *fp = tmpfile();
        assert(fp != NULL);
        erhaiPrintTraceSummaryJson(fp, &js);
        assert(fseek(fp, 0, SEEK_END) == 0);
        long sz = ftell(fp);
        assert(sz > 100);
        rewind(fp);
        char *buf = (char *)calloc(1, (size_t)sz + 1);
        assert(buf != NULL);
        assert(fread(buf, 1, (size_t)sz, fp) == (size_t)sz);
        fclose(fp);
        assert(strstr(buf, "nan") == NULL && strstr(buf, "NaN") == NULL);
        assert(strstr(buf, "inf") == NULL && strstr(buf, "Inf") == NULL);
        free(buf);
    }
    free(ok_buf); free(live_buf); free(zbuf); free(cap0_next1); free(trunc_hdr); free(unalloc); free(empty_valid);
}

int main(void) {
    test_display_fence_intervals();
    test_pipeline_decomposition();
    test_ring_wrap_and_fence_wrap();
    test_fence_known_only_at_fence_done();
    test_phase0_packers_and_bit_layout();
    test_phase0_layer_attribution_and_retries();
    test_dynamic_tables_and_wrap_decoding();
    test_phase0_edge_cases_and_json();
    puts("test_bench_host: OK");
    return 0;
}
