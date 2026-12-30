// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <stdio.h>
#include <string.h>
#include "TouchPacer.h"

using namespace sm8750touch;

#define CHECK(c) do { if (!(c)) { printf("%s:%d: %s\n", __FILE__, __LINE__, #c); return 1; } } while (0)

static uint16_t slotX(const uint8_t report[kScreenReportBytes], unsigned s = 0)
{
    const size_t off = 1 + s * kScreenSlotBytes + 2;
    return uint16_t(report[off] | (uint16_t(report[off + 1]) << 8));
}

static uint16_t slotY(const uint8_t report[kScreenReportBytes], unsigned s = 0)
{
    const size_t off = 1 + s * kScreenSlotBytes + 4;
    return uint16_t(report[off] | (uint16_t(report[off + 1]) << 8));
}

static uint8_t slotFlags(const uint8_t report[kScreenReportBytes], unsigned s = 0)
{
    return report[1 + s * kScreenSlotBytes];
}

int main()
{
    // Period calculation across display refresh rates (clamped 6..14 ms, 0.85x frame period).
    CHECK(touchMovePeriodNs(0) == 7083333ULL);
    CHECK(touchMovePeriodNs(60000) == 14000000ULL);
    CHECK(touchMovePeriodNs(90000) == 9444444ULL);
    CHECK(touchMovePeriodNs(120000) == 7083333ULL);
    CHECK(touchMovePeriodNs(144000) == 6000000ULL);
    CHECK(touchMovePeriodNs(240000) == 6000000ULL);

    // 540 Hz (1.85 ms step) move stream on a 90 Hz display coalesces to ~106 Hz with latest coords and timestamps.
    {
        NativeRouter router{};
        TouchPacer pacer{};
        NativeOut in{};
        PacerOut out{};
        constexpr uint32_t k90Hz = 90000u;
        constexpr uint64_t kStepNs = 1850000ULL;
        const uint64_t startNs = 1000000000ULL;

        NativeContact c{1, false, 100, 100};
        nativeUpdate(router, &c, 1, 2000, 2000, in);
        pacer.accept(in, 1000, startNs, k90Hz, out);
        CHECK(out.count == 1 && out.tsAbs[0] == 1000 && pacer.coalesced == 0);

        unsigned emitted = 1;
        uint64_t lastTs = 1000;
        for (unsigned i = 1; i <= 54; ++i) {
            c.x = int32_t(100 + i * 10);
            const uint64_t tNs = startNs + i * kStepNs;
            const uint64_t tAbs = 1000 + i * 100;
            nativeUpdate(router, &c, 1, 2000, 2000, in);
            CHECK(in.count == 1 && in.noteCount == 0);
            pacer.accept(in, tAbs, tNs, k90Hz, out);
            if (out.count) {
                CHECK(out.count == 1 && out.tsAbs[0] == tAbs && out.tsAbs[0] > lastTs);
                CHECK(slotX(out.report[0]) == screenScale(c.x, 2000));
                lastTs = out.tsAbs[0];
                ++emitted;
            }
        }
        // ~100 ms of 540 Hz input at 9.44 ms period should emit ~10-12 reports, coalescing the rest.
        CHECK(emitted >= 9 && emitted <= 12);
        CHECK(emitted + pacer.coalesced == 55);
    }

    // State transitions (down, multi-finger down, up, palm, cancel) bypass pacing with zero delay.
    {
        NativeRouter router{};
        TouchPacer pacer{};
        NativeOut in{};
        PacerOut out{};
        const uint64_t t0 = 5000000ULL;
        const NativeContact c1{1, false, 100, 100};
        const NativeContact c2[2] = {{1, false, 100, 100}, {2, false, 500, 500}};
        nativeUpdate(router, &c1, 1, 2000, 2000, in);
        pacer.accept(in, 10, t0, 90000, out);
        CHECK(out.count == 1 && out.tsAbs[0] == 10);

        nativeUpdate(router, c2, 2, 2000, 2000, in);
        pacer.accept(in, 20, t0 + 1000000ULL, 90000, out);
        CHECK(out.count == 1 && out.tsAbs[0] == 20);

        nativeUpdate(router, &c1, 1, 2000, 2000, in);
        pacer.accept(in, 30, t0 + 2000000ULL, 90000, out);
        CHECK(out.count == 1 && out.tsAbs[0] == 30);

        const NativeContact palm{1, true, 100, 100};
        nativeUpdate(router, &palm, 1, 2000, 2000, in);
        pacer.accept(in, 40, t0 + 3000000ULL, 90000, out);
        CHECK(out.count == 2 && out.tsAbs[0] == 40 && out.tsAbs[1] == 40);
        CHECK((slotFlags(out.report[0]) & kSlotUntouch) != 0);

        // Cancel also bypasses pacing immediately.
        nativeReset(router);
        pacer.reset();
        nativeUpdate(router, &c1, 1, 2000, 2000, in);
        pacer.accept(in, 50, t0, 90000, out);
        CHECK(out.count == 1);
        nativeCancel(router, in);
        pacer.accept(in, 60, t0 + 1000000ULL, 90000, out);
        CHECK(out.count == 2 && out.tsAbs[0] == 60 && out.tsAbs[1] == 60);
    }

    // Pre-lift flush: pending move at t=2 ms is emitted with its original timestamp BEFORE lift at t=4 ms.
    {
        NativeRouter router{};
        TouchPacer pacer{};
        NativeOut in{};
        PacerOut out{};
        const uint64_t t0 = 10000000ULL;
        const NativeContact down{1, false, 200, 1000};
        const NativeContact move{1, false, 200, 400};
        nativeUpdate(router, &down, 1, 2000, 2000, in);
        pacer.accept(in, 100, t0, 90000, out);
        CHECK(out.count == 1);

        nativeUpdate(router, &move, 1, 2000, 2000, in);
        pacer.accept(in, 200, t0 + 2000000ULL, 90000, out);
        CHECK(out.count == 0 && pacer.hasPending && pacer.coalesced == 1);

        nativeUpdate(router, nullptr, 0, 2000, 2000, in);
        pacer.accept(in, 400, t0 + 4000000ULL, 90000, out);
        CHECK(out.count == 2 && !pacer.hasPending);
        CHECK(out.tsAbs[0] == 200 && slotY(out.report[0]) == screenScale(400, 2000) && (slotFlags(out.report[0]) & kSlotTip));
        CHECK(out.tsAbs[1] == 400 && (slotFlags(out.report[1]) & kSlotTip) == 0);
    }

    // Stationary dedup: identical scaled move frames emit zero reports.
    {
        NativeRouter router{};
        TouchPacer pacer{};
        NativeOut in{};
        PacerOut out{};
        const NativeContact c{1, false, 300, 300};
        nativeUpdate(router, &c, 1, 2000, 2000, in);
        pacer.accept(in, 10, 0, 90000, out);
        CHECK(out.count == 1);
        nativeUpdate(router, &c, 1, 2000, 2000, in);
        pacer.accept(in, 20, 20000000ULL, 90000, out);
        CHECK(out.count == 0 && !pacer.hasPending && pacer.coalesced == 1);
    }

    // Trailing flush: pending move after silence is bounded by waitMs() and flushed with original sampleAbs.
    {
        NativeRouter router{};
        TouchPacer pacer{};
        NativeOut in{};
        PacerOut out{};
        const uint64_t t0 = 50000000ULL;
        const NativeContact down{1, false, 100, 100};
        const NativeContact move{1, false, 900, 100};
        nativeUpdate(router, &down, 1, 2000, 2000, in);
        pacer.accept(in, 1000, t0, 90000, out);
        CHECK(pacer.waitMs(t0, 90000, 60000) == 60000);

        nativeUpdate(router, &move, 1, 2000, 2000, in);
        pacer.accept(in, 2000, t0 + 2000000ULL, 90000, out);
        CHECK(out.count == 0 && pacer.hasPending);
        const uint32_t w = pacer.waitMs(t0 + 2000000ULL, 90000, 60000);
        CHECK(w >= 7 && w <= 9);

        pacer.flush(t0 + 5000000ULL, 90000, out);
        CHECK(out.count == 0 && pacer.hasPending);
        pacer.flush(t0 + 9500000ULL, 90000, out);
        CHECK(out.count == 1 && !pacer.hasPending && out.tsAbs[0] == 2000);
        CHECK(slotX(out.report[0]) == screenScale(900, 2000));
    }

    // Returning to lastEmitted while another move is pending keeps the pending slot so return motion flushes.
    {
        NativeRouter router{};
        TouchPacer pacer{};
        NativeOut in{};
        PacerOut out{};
        const uint64_t t0 = 10000000ULL;
        const NativeContact a{1, false, 100, 100}, b{1, false, 500, 100};
        nativeUpdate(router, &a, 1, 2000, 2000, in);
        pacer.accept(in, 1, t0, 90000, out);
        nativeUpdate(router, &b, 1, 2000, 2000, in);
        pacer.accept(in, 2, t0 + 2000000ULL, 90000, out);
        CHECK(pacer.hasPending);
        nativeUpdate(router, &a, 1, 2000, 2000, in);
        pacer.accept(in, 3, t0 + 4000000ULL, 90000, out);
        CHECK(out.count == 0 && pacer.hasPending && pacer.pendingAbs == 3);
        pacer.flush(t0 + 10000000ULL, 90000, out);
        CHECK(out.count == 1 && out.tsAbs[0] == 3 && slotX(out.report[0]) == screenScale(100, 2000));
    }

    puts("touch pacer: paced, deduped, flushed and timestamped");
    return 0;
}
