// SPDX-License-Identifier: BSD-2-Clause-Patent
// Refresh-rate-coupled move pacing and coalescing for native HID touch screens.
// State transitions (down, up, cancel, palm, full) bypass pacing with zero delay;
// steady-state moves are coalesced to ~0.85x the active display frame period while
// preserving original hardware capture timestamps and flushing pending moves before lifts.
#ifndef SM8750_TOUCH_PACER_H
#define SM8750_TOUCH_PACER_H

#include <stdint.h>
#include <string.h>
#include "TouchNative.h"

namespace sm8750touch {

// Bounds move pacing between ~167 Hz (6 ms) and ~71 Hz (14 ms); 0.85x frame period avoids vsync beat judder.
constexpr uint64_t kTouchMoveMinPeriodNs = 6000000ULL;
constexpr uint64_t kTouchMoveMaxPeriodNs = 14000000ULL;
constexpr uint32_t kTouchDefaultRefreshMhz = 120000u;

inline uint64_t touchMovePeriodNs(uint32_t refreshMhz)
{
    const uint32_t mhz = refreshMhz ? refreshMhz : kTouchDefaultRefreshMhz;
    // refreshMhz is milli-Hz, so 1e12 ns/s * 1000 mHz/Hz = 1e12 / mhz ns per frame.
    const uint64_t frameNs = 1000000000000ULL / mhz;
    const uint64_t periodNs = frameNs * 85ULL / 100ULL;
    if (periodNs < kTouchMoveMinPeriodNs) return kTouchMoveMinPeriodNs;
    if (periodNs > kTouchMoveMaxPeriodNs) return kTouchMoveMaxPeriodNs;
    return periodNs;
}

// Up to 3 reports: an optional pre-lift pending move flush plus up to kNativeMaxReports (2).
constexpr unsigned kPacerMaxReports = kNativeMaxReports + 1;

struct PacerOut {
    unsigned count = 0;
    uint8_t report[kPacerMaxReports][kScreenReportBytes]{};
    uint64_t tsAbs[kPacerMaxReports]{};
};

struct TouchPacer {
    bool hasLastEmitted = false;
    bool hasPending = false;
    uint8_t lastEmitted[kScreenReportBytes]{};
    uint8_t pending[kScreenReportBytes]{};
    uint64_t lastEmitNs = 0;
    uint64_t pendingAbs = 0;
    uint64_t pendingNs = 0;
    uint32_t coalesced = 0;
    uint32_t lastPeriodUs = 0;

    void reset()
    {
        hasLastEmitted = false;
        hasPending = false;
        lastEmitNs = 0;
        pendingAbs = 0;
        pendingNs = 0;
        memset(lastEmitted, 0, sizeof(lastEmitted));
        memset(pending, 0, sizeof(pending));
    }

    void accept(const NativeOut &in, uint64_t sampleAbs, uint64_t nowNs, uint32_t refreshMhz, PacerOut &out)
    {
        out.count = 0;
        if (in.count == 0) return;

        const uint64_t periodNs = touchMovePeriodNs(refreshMhz);
        lastPeriodUs = uint32_t(periodNs / 1000ULL);

        // nativeUpdate() appends a NativeNote for every down, up, cancel, palm, or full event.
        const bool isPureMove = (in.count == 1 && in.noteCount == 0 && hasLastEmitted);
        if (!isPureMove) {
            if (hasPending && memcmp(pending, lastEmitted, kScreenReportBytes) != 0)
                emit(out, pending, pendingAbs, nowNs);
            hasPending = false;
            for (unsigned i = 0; i < in.count && out.count < kPacerMaxReports; ++i)
                emit(out, in.report[i], sampleAbs, nowNs);
            return;
        }

        const uint8_t *move = in.report[0];
        if (!hasPending && memcmp(move, lastEmitted, kScreenReportBytes) == 0) {
            ++coalesced;
            return;
        }
        if (nowNs >= lastEmitNs && nowNs - lastEmitNs >= periodNs) {
            hasPending = false;
            emit(out, move, sampleAbs, nowNs);
            return;
        }
        memcpy(pending, move, kScreenReportBytes);
        pendingAbs = sampleAbs;
        pendingNs = nowNs;
        hasPending = true;
        ++coalesced;
    }

    void flush(uint64_t nowNs, uint32_t refreshMhz, PacerOut &out)
    {
        out.count = 0;
        if (!hasPending) return;
        const uint64_t periodNs = touchMovePeriodNs(refreshMhz);
        lastPeriodUs = uint32_t(periodNs / 1000ULL);
        if (nowNs >= lastEmitNs && nowNs - lastEmitNs >= periodNs) {
            hasPending = false;
            emit(out, pending, pendingAbs, nowNs);
        }
    }

    uint32_t waitMs(uint64_t nowNs, uint32_t refreshMhz, uint32_t maxWaitMs) const
    {
        if (!hasPending) return maxWaitMs;
        const uint64_t periodNs = touchMovePeriodNs(refreshMhz);
        if (nowNs >= lastEmitNs && nowNs - lastEmitNs >= periodNs) return 1u < maxWaitMs ? 1u : maxWaitMs;
        const uint64_t elapsed = nowNs >= lastEmitNs ? (nowNs - lastEmitNs) : 0ULL;
        const uint64_t rem = periodNs - elapsed;
        uint32_t ms = uint32_t((rem + 999999ULL) / 1000000ULL);
        if (!ms) ms = 1u;
        return ms < maxWaitMs ? ms : maxWaitMs;
    }

private:
    void emit(PacerOut &out, const uint8_t bytes[kScreenReportBytes], uint64_t tsAbs, uint64_t nowNs)
    {
        memcpy(out.report[out.count], bytes, kScreenReportBytes);
        out.tsAbs[out.count] = tsAbs;
        ++out.count;
        memcpy(lastEmitted, bytes, kScreenReportBytes);
        hasLastEmitted = true;
        lastEmitNs = nowNs;
    }
};

}  // namespace sm8750touch

#endif
