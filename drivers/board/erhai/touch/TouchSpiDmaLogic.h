// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure logic for QUPv3_1 SE4 (SPI4) SE-DMA transport, DFS clock planning, apps_smmu SID 0xa3
// domain management, GCC wrap1/s4 clock voting, and split 65/120B read telemetry (Refs #1130).
// Register facts: yzddmr6/linux-sm8750@e87020348141086978e542fcd9661fbf4359e82a.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "../../../common/geni/GeniSerial.h"
#include "../../../soc/wifi/Sm8750Wifi/WifiSmmuWindow.h"

namespace erhaitouch {

namespace spi4hw {
// sm8750.dtsi:1684-1693,1998-2005; gcc-sm8750.c:159-169,767-782,2049-2235,2447-2475,3171.
constexpr uint32_t kSpiBase = 0x00a90000u, kSpiSize = 0x4000u, kSpiGicSpi = 357u;
constexpr uint32_t kWrapperBase = 0x00ac0000u, kWrapperSize = 0x2000u, kWrapperHwVer = 0x04u;
constexpr uint32_t kGccBase = 0x00100000u, kGccSize = 0x60000u;
constexpr uint32_t kVoteReg = 0x52008u, kVote2Reg = 0x52010u;
constexpr uint32_t kWrapVoteBits = 0x003c0000u;       // BIT(18..21): core_2x, core, m_ahb, s_ahb
constexpr uint32_t kWrapSeVoteMask = 0x1fc00000u;     // BIT(22..28): wrap1 s0..s6
constexpr uint32_t kWrapSeVote2Mask = 0x20010000u;    // 0x52010 BIT(16) s7 | BIT(29) qspi_ref
constexpr uint32_t kEngineVoteBit = 1u << 26;         // wrap1 s4
constexpr uint32_t kBranchCbcr[5] = {0x23140u, 0x23144u, 0x23148u, 0x2315cu, 0x183ccu};
constexpr uint32_t kBranchVoteBit[5] = {1u << 20, 1u << 21, 1u << 19, 1u << 18, kEngineVoteBit};
constexpr bool kBranchHwcg[5] = {true, true, false, false, false};  // gcc-sm8750.c:2450-2466
constexpr uint32_t kEngineRcg = 0x183dcu;             // gcc_qupv3_wrap1_s4_clk_src (DFS)
constexpr uint32_t kSmmuBase = 0x15000000u, kSmmuSize = 0x100000u, kWrapperSid = 0xa3u;
constexpr uint32_t kGeniClkCtrlRo = 0x60u;            // geni-se.h:90 GENI_CLK_CTRL_RO

// Timeouts: clk-branch.c:80 (200 us CBCR), Sm8750GpuPower.c:85 (50 ms lock),
// spi-geni-qcom.c:1138,1146,1153,1158 / KeyboardUart.cpp:156,347 (cancel / DMA reset), VideoSmmu.h:59 (TLB sync).
constexpr uint32_t kCbcrTimeoutUs = 200u;
constexpr uint32_t kLockTimeoutUs = 50000u;
// spi-geni-qcom.c:1138,1146 geni_se_cancel_m_cmd / geni_se_abort_m_cmd; KeyboardUart.cpp:156 (1 ms poll).
constexpr uint32_t kCancelTimeoutUs = 1000u;
// spi-geni-qcom.c:1153,1158 TX_RESET_DONE poll; KeyboardUart.cpp:347 (20 ms DMA FSM reset poll).
constexpr uint32_t kResetTimeoutUs = 20000u;
// Deliberate 50 ms single-transfer bound (> 20 ms KeyboardUart.cpp:477; spi-geni-qcom.c:177 handle_se_timeout).
constexpr uint32_t kXferTimeoutUs = 50000u;
// Same 100 ms bounded TLB sync window as drivers/soc/video/VideoSmmu.h:59 (kSyncPolls = 100000 x 1 us).
constexpr uint32_t kTlbSyncTimeoutUs = 100000u;

// geni-se.h:35 GENI_SE_SPI = 1; spi-geni-qcom.c:28-76,320-340,892-955,1000-1065.
constexpr uint32_t kProtoSpi = 1u;
constexpr uint32_t kSpiCpha = 0x224u;
constexpr uint32_t kSpiLoopback = 0x22cu;
constexpr uint32_t kSpiCpol = 0x230u;
constexpr uint32_t kSpiDemuxOutInv = 0x24cu;
constexpr uint32_t kSpiDemuxSel = 0x250u;
constexpr uint32_t kSpiTransCfg = 0x25cu;
constexpr uint32_t kSpiWordLen = 0x268u;
constexpr uint32_t kSpiTxTransLen = 0x26cu;
constexpr uint32_t kSpiRxTransLen = 0x270u;
constexpr uint32_t kSpiPrePostDly = 0x274u;
// spi-geni-qcom.c:76 SPI_DELAY_CNT (0 disables extra inter-word delay).
constexpr uint32_t kSpiDelayCnt = 0x278u;
constexpr uint32_t kSpiTxOnly = 1u;
constexpr uint32_t kSpiRxOnly = 2u;
constexpr uint32_t kSpiFullDuplex = kSpiTxOnly | kSpiRxOnly;  // 3u: spi-geni-qcom.c:895-905
constexpr uint32_t kSpiWordLen8 = 4u;                 // 8 - 4 (MIN_WORD_LEN)

// qcom-geni-se.c:268-271,317-340,408-429,539-591,797-810: 4x8 MSB-first packing.
constexpr uint32_t kSpiPack0 = 0x0007f8feu;
constexpr uint32_t kSpiPack1 = 0x000ffefeu;
constexpr uint32_t kSpiByteGran = 0u;

// geni-se.h:124-158,305-307; SE-DMA TX/RX registers.
constexpr uint32_t kDmaTxPtrLo = 0xc30u, kDmaTxPtrHi = 0xc34u, kDmaTxAttr = 0xc38u, kDmaTxLen = 0xc3cu;
constexpr uint32_t kDmaTxIrqStat = 0xc40u, kDmaTxIrqClr = 0xc44u, kDmaTxIrqSet = 0xc4cu;
constexpr uint32_t kDmaTxReset = 0xc58u;
constexpr uint32_t kDmaRxPtrLo = 0xd30u, kDmaRxPtrHi = 0xd34u, kDmaRxAttr = 0xd38u, kDmaRxLen = 0xd3cu;
constexpr uint32_t kDmaRxIrqStat = 0xd40u, kDmaRxIrqClr = 0xd44u, kDmaRxIrqSet = 0xd4cu;
constexpr uint32_t kDmaRxLenIn = 0xd54u, kDmaRxReset = 0xd58u;
constexpr uint32_t kDmaDebug0 = 0xe40u;
constexpr uint32_t kDmaTxActive = 1u, kDmaRxActive = 2u;
constexpr uint32_t kDmaDone = 1u, kDmaEot = 2u, kDmaBusError = 4u, kDmaResetDone = 8u;
constexpr uint32_t kDmaIrqEnable = kDmaDone | kDmaEot | kDmaBusError;
constexpr uint32_t kDmaAttrEotBuf = 1u;
constexpr uint32_t kSeIrqSpi = 0x7u;                  // DMA_RX | DMA_TX | GENI_M (no secondary sequencer)
constexpr uint32_t kMErrorMask = 0x0eu | (1u << 24) | (1u << 25) | (1u << 28) | (1u << 29);

// Disjoint halves of one 4 KiB IOVA page (matches QupDma.h:7; txSize holds 1+1024B firmware chunks).
constexpr uint32_t kRxBus = 0x40000000u;
constexpr uint32_t kTxBus = 0x40000800u;
constexpr uint32_t kDmaBufHalf = 2048u;
constexpr uint32_t kSmmuLockTag = 0x544f5530u;        // 'TOU0'
constexpr uint32_t kGccVoteTag = 0x45544348u;         // 'ETCH'
// SmmuIdentity.h:19 / VideoSmmu.h:45: SM8750 keeps TBI bits (0x60) in CB_TCR2 and echoes ASID in CB_TTBR1_HI[23:16].
constexpr uint32_t kTcr2Fields = 0x0003801fu;
constexpr uint32_t kTtbr1AsidMask = 0x00ff0000u;
}  // namespace spi4hw

// Single-writer (touch worker), concurrent-reader (sysctl) bucket with a seqlock so snapshots never tear.
struct SpiReadBucket {
    uint32_t seq = 0;
    uint64_t count = 0, totalUs = 0;
    uint32_t maxUs = 0;
    void record(uint32_t us) {
        const uint32_t s = __atomic_load_n(&seq, __ATOMIC_RELAXED);
        __atomic_store_n(&seq, s + 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&count, __atomic_load_n(&count, __ATOMIC_RELAXED) + 1u, __ATOMIC_RELAXED);
        __atomic_store_n(&totalUs, __atomic_load_n(&totalUs, __ATOMIC_RELAXED) + us, __ATOMIC_RELAXED);
        const uint32_t m = __atomic_load_n(&maxUs, __ATOMIC_RELAXED);
        if (us > m) __atomic_store_n(&maxUs, us, __ATOMIC_RELAXED);
        __atomic_store_n(&seq, s + 2u, __ATOMIC_RELEASE);
    }
    struct Snapshot {
        uint64_t count, totalUs;
        uint32_t maxUs;
        uint32_t meanUs() const { return count ? uint32_t(totalUs / count) : 0u; }
    };
    Snapshot snapshot() const {
        for (unsigned tries = 0; tries < 64u; ++tries) {
            const uint32_t s1 = __atomic_load_n(&seq, __ATOMIC_ACQUIRE);
            if (s1 & 1u) continue;
            const uint64_t c = __atomic_load_n(&count, __ATOMIC_RELAXED);
            const uint64_t t = __atomic_load_n(&totalUs, __ATOMIC_RELAXED);
            const uint32_t m = __atomic_load_n(&maxUs, __ATOMIC_RELAXED);
            const uint32_t s2 = __atomic_load_n(&seq, __ATOMIC_ACQUIRE);
            if (s1 == s2) return {c, t, m};
        }
        return {__atomic_load_n(&count, __ATOMIC_RELAXED),
                __atomic_load_n(&totalUs, __ATOMIC_RELAXED),
                __atomic_load_n(&maxUs, __ATOMIC_RELAXED)};
    }
};

struct SpiReadStats {
    SpiReadBucket all, touch65, pen120;
    void record(unsigned frameBytes, uint32_t us, unsigned touchBytes = 65u) {
        all.record(us);
        (frameBytes <= touchBytes ? touch65 : pen120).record(us);
    }
};

// 07a: tracks whether NT36536 remains on NT36536_REPORT's page across consecutive reads.
// Single-writer on the touch worker; counters use atomic relaxed accesses for concurrent sysctl reads.
struct ReportPageCache {
    bool valid = false;
    uint64_t hits = 0, misses = 0;
    uint32_t resyncs = 0;
    void invalidate() { valid = false; }
    bool shouldSelect() {
        if (valid) {
            __atomic_store_n(&hits, __atomic_load_n(&hits, __ATOMIC_RELAXED) + 1u, __ATOMIC_RELAXED);
            return false;
        }
        __atomic_store_n(&misses, __atomic_load_n(&misses, __ATOMIC_RELAXED) + 1u, __ATOMIC_RELAXED);
        return true;
    }
    void markSelected() { valid = true; }
    void onBadChecksum(bool usedCache) {
        valid = false;
        if (usedCache)
            __atomic_store_n(&resyncs, __atomic_load_n(&resyncs, __ATOMIC_RELAXED) + 1u, __ATOMIC_RELAXED);
    }
    uint64_t hitCount() const { return __atomic_load_n(&hits, __ATOMIC_RELAXED); }
    uint64_t missCount() const { return __atomic_load_n(&misses, __ATOMIC_RELAXED); }
    uint32_t resyncCount() const { return __atomic_load_n(&resyncs, __ATOMIC_RELAXED); }
};

// Reject 0xffffffff (failed read) and require the APCS vote bit when accepting HW_CTL on a hwcg branch.
inline bool spi4BranchReady(uint32_t cbcr, bool hwcg, bool voteSet) {
    if (cbcr == 0xffffffffu) return false;
    return !(cbcr >> 31) || (hwcg && voteSet && (cbcr & 2u));
}

// gcc_parent_map_0 (gcc-sm8750.c:159-169): 0=BI_TCXO, 1=GPLL0_MAIN, 6=GPLL0_EVEN.
inline uint32_t decodeWrap1RcgRate(uint32_t cfg, uint32_t m, uint32_t negN) {
    const unsigned parent = (cfg >> 8) & 7u, div = cfg & 31u;
    uint64_t hz = parent == 0 ? 19200000ull : parent == 1 ? 600000000ull : parent == 6 ? 300000000ull : 0ull;
    if (div) hz = hz * 2ull / (1ull + div);
    if ((cfg >> 12) & 3u) {
        const uint64_t num = m & 0xffffu, den = ((~negN) & 0xffffu) + num;
        hz = den ? hz * num / den : 0ull;
    }
    return uint32_t(hz);
}

struct Spi4VoteState {
    bool cbcrReady = false, clockRestored = true, voteAfterValid = true;
    const char *error = nullptr;
    uint32_t voteBefore = 0, vote2Before = 0, voteAfter = 0, vote2After = 0, votesAdded = 0;
};

template <class GccRd, class GccWr, class Lock>
inline bool spi4VotesOff(Spi4VoteState &s, GccRd gccRd, GccWr gccWr, Lock voteLock) {
    using namespace spi4hw;
    if (!s.votesAdded) {
        s.clockRestored = true;
        return true;
    }
    if (!voteLock(true)) {
        s.clockRestored = false;
        s.voteAfterValid = false;
        if (!s.error) s.error = "gcc restore lock timeout";
        return false;
    }
    const uint32_t v = gccRd(kVoteReg), v2 = gccRd(kVote2Reg);
    if (v == 0xffffffffu || v2 == 0xffffffffu) {
        s.clockRestored = false;
        s.voteAfterValid = false;
        if (!s.error) s.error = "gcc restore read failed";
        voteLock(false);
        return false;
    }
    const bool dropWrap = ((v & ~(s.votesAdded & kEngineVoteBit)) & kWrapSeVoteMask) == 0 && (v2 & kWrapSeVote2Mask) == 0;
    const uint32_t clearMask = (s.votesAdded & kEngineVoteBit) | (dropWrap ? (s.votesAdded & kWrapVoteBits) : 0u);
    if (clearMask) gccWr(kVoteReg, v & ~clearMask);
    s.voteAfter = gccRd(kVoteReg);
    s.vote2After = gccRd(kVote2Reg);
    s.voteAfterValid = s.voteAfter != 0xffffffffu && s.vote2After != 0xffffffffu;
    s.clockRestored = s.voteAfterValid && (s.voteAfter & clearMask) == 0;
    voteLock(false);
    if (s.clockRestored) {
        s.votesAdded = 0;
        s.cbcrReady = false;
    } else if (!s.error) {
        s.error = "gcc restore verify failed";
    }
    return s.clockRestored;
}

template <class GccRd, class GccWr, class Lock, class NowUs>
inline bool spi4VotesOn(Spi4VoteState &s, GccRd gccRd, GccWr gccWr, Lock voteLock, NowUs nowUs) {
    using namespace spi4hw;
    // Preserve any un-released vote bits from a prior failed spi4VotesOff().
    const uint32_t priorAdded = s.votesAdded;
    s = {};
    s.votesAdded = priorAdded;
    const uint32_t voteBefore = gccRd(kVoteReg), vote2Before = gccRd(kVote2Reg);
    s.voteBefore = voteBefore;
    s.vote2Before = vote2Before;
    s.voteAfter = voteBefore;
    s.vote2After = vote2Before;
    if (voteBefore == 0xffffffffu || vote2Before == 0xffffffffu) {
        s.voteAfterValid = false;
        s.error = "gcc vote read failed";
        return false;
    }
    bool ready = true;
    for (unsigned i = 0; i < 5; ++i)
        ready &= spi4BranchReady(gccRd(kBranchCbcr[i]), kBranchHwcg[i], (voteBefore & kBranchVoteBit[i]) != 0);
    if (!ready) {
        if (!voteLock(true)) {
            s.error = "gcc vote lock timeout";
            return false;
        }
        const uint32_t v = gccRd(kVoteReg), v2 = gccRd(kVote2Reg);
        if (v == 0xffffffffu || v2 == 0xffffffffu) {
            voteLock(false);
            s.voteAfterValid = false;
            s.error = "gcc vote read failed";
            return false;
        }
        s.voteBefore = v;
        s.vote2Before = v2;
        s.vote2After = v2;
        const uint32_t allMask = kWrapVoteBits | kEngineVoteBit;
        const uint32_t newlyAdded = allMask & ~v;
        s.votesAdded = priorAdded | newlyAdded;
        if (newlyAdded) {
            gccWr(kVoteReg, v | newlyAdded);
            const uint32_t after = gccRd(kVoteReg);
            s.voteAfter = after;
            s.voteAfterValid = after != 0xffffffffu;
            if (after == 0xffffffffu || (after & allMask) != allMask) {
                voteLock(false);
                s.error = "gcc vote verify failed";
                spi4VotesOff(s, gccRd, gccWr, voteLock);
                return false;
            }
        }
        voteLock(false);
        const uint64_t deadline = nowUs() + kCbcrTimeoutUs;
        for (;;) {
            ready = true;
            for (unsigned i = 0; i < 5; ++i)
                ready &= spi4BranchReady(gccRd(kBranchCbcr[i]), kBranchHwcg[i], true);
            if (ready || nowUs() >= deadline) break;
        }
    }
    s.cbcrReady = ready;
    if (!ready) {
        s.error = "cbcr poll timeout";
        spi4VotesOff(s, gccRd, gccWr, voteLock);
        return false;
    }
    return true;
}

struct SpiClockPlan {
    bool ok = false;
    const char *why = nullptr;
    uint32_t clkSel = 0, sourceHz = 0, divider = 0, serMClkCfg = 0, actualHz = 0;
};

// Picks the DFS source + integer divider producing the highest SPI clock <= maxHz (exact match first).
inline SpiClockPlan planSpiClock(uint32_t maxHz, const uint32_t *dfsRates, unsigned count) {
    SpiClockPlan p{};
    if (!maxHz || !dfsRates || !count) {
        p.why = "missing clock target or DFS rates";
        return p;
    }
    uint32_t bestHz = 0, bestDiv = ~0u;
    for (unsigned i = 0; i < count; ++i) {
        const uint32_t src = dfsRates[i];
        if (!src) continue;
        const uint32_t div = uint32_t((uint64_t(src) + maxHz - 1u) / maxHz);
        if (!div || div > geni::kClkDivMax) continue;
        const uint32_t out = src / div;
        if (out > maxHz) continue;
        if (out > bestHz || (out == bestHz && div < bestDiv)) {
            bestHz = out;
            bestDiv = div;
            p.clkSel = i;
            p.sourceHz = src;
            p.divider = div;
            p.actualHz = out;
            if (out == maxHz) break;
        }
    }
    if (!bestHz) {
        p.why = "no usable DFS clock rate";
        return p;
    }
    p.serMClkCfg = geni::kSerClkEnable | (p.divider << geni::kClkDivShift);
    p.ok = true;
    return p;
}

struct TouchSmmuPlan {
    sm8750wifi::iova::Plan base{};
    uint32_t firstS1 = 0, freeSlots = 0, freeS1Banks = 0;
    uint32_t oldSmr = 0, oldS2cr = 0, oldControl = 0;
    uint32_t matches = 0;
    const char *error = nullptr;
};

// Full-range stage-1 apps_smmu planner for QUPv3_1 (SID 0xa3).
// Checks SCR0, IDR0.S1TS, IDR2.PTFS4K, firstS1, TTBR0/1==0, and scans ALL banks [firstS1, banks)
// including bank 0 and banks-1 (unlike WifiSmmuWindow.h:198 plan()).
template <class Read>
inline TouchSmmuPlan planTouchSmmu(uint16_t sid, uint32_t smmuBytes, Read rd) {
    using namespace sm8750wifi::iova;
    TouchSmmuPlan out{};
    auto &p = out.base;
    const uint32_t scr0 = rd(0);
    p.idr0 = rd(kIdr0);
    const uint32_t idr1 = rd(kIdr1);
    p.idr2 = rd(kIdr2);
    if ((scr0 & 1u) || ((p.idr0 & (1u << 8)) && (scr0 & (1u << 3)))) {
        out.error = p.error = "SMMU disabled or extended stream format";
        return out;
    }
    if (!(p.idr0 & kIdr0S1ts) || !(p.idr2 & kIdr2Ptfs4k)) {
        out.error = p.error = "no stage 1 translation with 4 KiB pages";
        return out;
    }
    p.groups = p.idr0 & 0xffu;
    if (p.groups > 128u) p.groups = 128u;
    p.banks = idr1 & 0xffu;
    out.firstS1 = (idr1 >> 16) & 0xffu;
    p.pages = 1u << (((idr1 >> 28) & 7u) + 1u);
    if ((idr1 >> 31) || !p.groups || p.banks < 1u || p.banks > 128u || p.pages > 128u ||
        out.firstS1 >= p.banks || uint64_t(p.pages + p.banks) * 4096ull > smmuBytes) {
        out.error = p.error = "unsupported SMMU geometry";
        return out;
    }
    const unsigned oas = idr2Oas(p.idr2);
    if (oas < 1u) {
        out.error = p.error = "SMMU output size is 32 bits";
        return out;
    }
    p.pasize = oas > 5u ? 5u : oas;
    bool used[128]{};
    unsigned topFreeSlot = ~0u;
    for (unsigned i = 0; i < p.groups; ++i) {
        const uint32_t smr = rd(smrOffset(i)), s2cr = rd(s2crOffset(i));
        if (!(smr >> 31)) {
            ++out.freeSlots;
            topFreeSlot = i;  // top-down avoids allocators searching from slot 0
            continue;
        }
        if (((s2cr >> 16) & 3u) == 0 && (s2cr & 0xffu) < p.banks) used[s2cr & 0xffu] = true;
        if (((smr ^ sid) & 0x7fffu & ~((smr >> 16) & 0x7fffu)) == 0) {
            if (!out.matches) {
                p.slot = i;
                p.smr = out.oldSmr = smr;
                p.s2cr = out.oldS2cr = s2cr;
                if (((s2cr >> 16) & 3u) == 0 && (s2cr & 0xffu) < p.banks)
                    out.oldControl = rd((p.pages + (s2cr & 0xffu)) * 4096u + kCbSctlr);
            }
            ++out.matches;
        }
    }
    if (out.matches > 1u) {
        out.error = p.error = "ambiguous SID match";
        return out;
    }
    if (out.matches == 1u) {
        if ((out.oldSmr >> 16) & 0x7fffu) {
            out.error = p.error = "masked SID match";
            return out;
        }
        const uint32_t type = (out.oldS2cr >> 16) & 3u;
        if (type == 3u || (type == 0u && ((out.oldS2cr & 0xffu) >= p.banks || (out.oldControl & kSctlrM)))) {
            out.error = p.error = "SID has active or unknown context";
            return out;
        }
        p.reuse = true;
    } else if (topFreeSlot == ~0u) {
        out.error = p.error = "no free stream-match group";
        return out;
    } else {
        p.slot = topFreeSlot;
        out.oldSmr = rd(smrOffset(p.slot));
        out.oldS2cr = rd(s2crOffset(p.slot));
    }
    // Scan every stage-1 bank [firstS1, banks), including bank 0 and banks-1.
    unsigned chosen = ~0u;
    for (unsigned b = p.banks; b-- > out.firstS1;) {
        const uint32_t cb = (p.pages + b) * 4096u;
        if (used[b] || (rd(cb + kCbSctlr) & kSctlrM) || rd(cb + kCbTtbr0Lo) || rd(cb + kCbTtbr0Hi) ||
            rd(cb + kCbTtbr1Lo) || rd(cb + kCbTtbr1Lo + 4))
            continue;
        ++out.freeS1Banks;
        if (chosen == ~0u) chosen = b;
    }
    if (chosen == ~0u) {
        out.error = p.error = "no free stage-1 context bank";
        return out;
    }
    p.bank = chosen;
    p.cb = (p.pages + chosen) * 4096u;
    return out;
}

// Returns 0 when every context bank and route register matches; otherwise bitmask of mismatched checks.
template <class Read>
inline uint32_t verifyTouchSmmuMask(const TouchSmmuPlan &tp, uint16_t sid, uint64_t tablePa, Read rd) {
    using namespace sm8750wifi::iova;
    if (tp.error) return 1u << 31;
    const auto &p = tp.base;
    uint32_t miss = 0;
    if (rd(smrOffset(p.slot)) != (0x80000000u | sid)) miss |= 1u << 0;
    if ((rd(s2crOffset(p.slot)) & 0x300ffu) != p.bank) miss |= 1u << 1;
    if (rd(cba2rOffset(p.bank)) != 1u) miss |= 1u << 2;
    if (rd(cbarOffset(p.bank)) != kCbarStage1) miss |= 1u << 3;
    if ((rd(p.cb + kCbSctlr) & kSctlrRequired) != kSctlrRequired) miss |= 1u << 4;
    if ((rd(p.cb + kCbTcr2) & spi4hw::kTcr2Fields) != (tcr2Window(p.pasize) & spi4hw::kTcr2Fields)) miss |= 1u << 5;
    if (rd(p.cb + kCbTtbr0Lo) != uint32_t(tablePa)) miss |= 1u << 6;
    if (rd(p.cb + kCbTtbr0Hi) != ttbr0Hi(tablePa, p.bank)) miss |= 1u << 7;
    if (rd(p.cb + kCbTtbr1Lo) != 0u) miss |= 1u << 8;
    // SmmuIdentity.h:92: EPD1=1 disables TTBR1 walks; SM8750 echoes the shared ASID byte into bits 23:16.
    if ((rd(p.cb + kCbTtbr1Lo + 4u) & ~spi4hw::kTtbr1AsidMask) != 0u) miss |= 1u << 9;
    if (rd(p.cb + kCbTcr) != kTcrWindow) miss |= 1u << 10;
    if (rd(p.cb + kCbContextIdr) != 0u) miss |= 1u << 11;
    if (rd(p.cb + kCbMair0) != kMair0Nc) miss |= 1u << 12;
    if (rd(p.cb + kCbMair1) != 0u) miss |= 1u << 13;
    return miss;
}

template <class Read>
inline bool verifyTouchSmmu(const TouchSmmuPlan &tp, uint16_t sid, uint64_t tablePa, Read rd) {
    return verifyTouchSmmuMask(tp, sid, tablePa, rd) == 0u;
}

// Matches SmmuIdentity.h:135-151 release contract: caller must confirm DMA idle first.
template <class Read, class Write, class Expired>
inline bool unwindTouchSmmu(const TouchSmmuPlan &tp, bool routeTouched, Read rd, Write wr, Expired expired) {
    using namespace sm8750wifi::iova;
    if (tp.error) return true;
    const auto &p = tp.base;
    if (routeTouched) {
        wr(smrOffset(p.slot), 0u);
        if (rd(smrOffset(p.slot)) & 0x80000000u) return false;
        const unsigned old = tp.oldS2cr & 0xffu;
        const bool legal = p.reuse && !(tp.oldS2cr & 0x30000u) && old < p.banks && old != p.bank &&
                           ((rd(cbarOffset(old)) >> 16) & 3u) == 1u && (rd(cba2rOffset(old)) & 1u);
        if (legal) {
            wr(s2crOffset(p.slot), tp.oldS2cr);
            if (rd(s2crOffset(p.slot)) != tp.oldS2cr) return false;
            wr(smrOffset(p.slot), tp.oldSmr);
            if (rd(smrOffset(p.slot)) != tp.oldSmr) return false;
        }
        wr(kTlbiAllNsNh, 0xffffffffu);
        wr(kTlbGSync, 0xffffffffu);
        while (rd(kTlbGStatus) & 1u)
            if (expired()) return false;
    }
    wr(p.cb + kCbSctlr, 0u);
    if (rd(p.cb + kCbSctlr) & kSctlrM) return false;
    wr(p.cb + kCbTlbiAll, 0xffffffffu);
    wr(p.cb + kCbTlbSync, 0xffffffffu);
    while (rd(p.cb + kCbTlbStatus) & 1u)
        if (expired()) return false;
    return true;
}

template <class SeRd, class SeWr, class NowUs>
inline bool quiesceSpi4(bool forceReset, SeRd seRd, SeWr seWr, NowUs nowUs) {
    using namespace spi4hw;
    seWr(geni::kSeIrqEn, 0u);
    auto stopSeq = [&](uint32_t active, uint32_t ctl, uint32_t stat, uint32_t clr) -> bool {
        if (!(seRd(geni::kGeniStatus) & active)) return true;
        seWr(ctl, geni::kCmdCancel);
        uint64_t end = nowUs() + kCancelTimeoutUs;
        while (!(seRd(stat) & geni::kIrqCmdCancel) && nowUs() < end) {}
        if (seRd(geni::kGeniStatus) & active) {
            seWr(ctl, geni::kCmdAbort);
            end = nowUs() + kCancelTimeoutUs;
            while ((seRd(geni::kGeniStatus) & active) && nowUs() < end) {}
        }
        seWr(clr, seRd(stat));
        return !(seRd(geni::kGeniStatus) & active);
    };
    auto resetDma = [&](bool tx) -> bool {
        const uint32_t stat = tx ? kDmaTxIrqStat : kDmaRxIrqStat;
        const uint32_t clr = tx ? kDmaTxIrqClr : kDmaRxIrqClr;
        seWr(clr, kDmaResetDone);
        seWr(tx ? kDmaTxReset : kDmaRxReset, 1u);
        const uint64_t end = nowUs() + kResetTimeoutUs;
        while (!(seRd(stat) & kDmaResetDone) && nowUs() < end) {}
        if (!(seRd(stat) & kDmaResetDone)) return false;
        seWr(clr, seRd(stat));
        return !(seRd(kDmaDebug0) & (tx ? kDmaTxActive : kDmaRxActive));
    };
    const bool mOk = stopSeq(geni::kMCmdActive, geni::kMCmdCtrl, geni::kMIrqStatus, geni::kMIrqClear);
    const bool sOk = stopSeq(geni::kSCmdActive, geni::kSCmdCtrl, geni::kSIrqStatus, geni::kSIrqClear);
    const uint32_t dbg = seRd(kDmaDebug0);
    const bool txOk = (!(dbg & kDmaTxActive) && !forceReset) || resetDma(true);
    const bool rxOk = (!(dbg & kDmaRxActive) && !forceReset) || resetDma(false);
    return mOk && sOk && txOk && rxOk &&
           !(seRd(geni::kGeniStatus) & (geni::kMCmdActive | geni::kSCmdActive)) &&
           !(seRd(kDmaDebug0) & (kDmaTxActive | kDmaRxActive));
}

struct Spi4ConfigResult {
    bool ok = false;
    bool quiesceFailed = false;
    const char *error = nullptr;
    uint32_t fwProto = 0, fwVer = 0, ifDisable = 0, dmaModeEn = 0, gsiEventEn = 0;
    uint32_t txFifoDepth = 0, txFifoWidth = 0, rxFifoDepth = 0, rxFifoWidth = 0;
    SpiClockPlan clock{};
};

template <class SeRd, class SeWr, class NowUs>
inline Spi4ConfigResult configureSpi4Dma(uint32_t maxHz, const uint32_t *dfsRates, unsigned dfsCount,
                                         uint32_t qupVersion, SeRd seRd, SeWr seWr, NowUs nowUs) {
    using namespace spi4hw;
    Spi4ConfigResult r{};
    if (qupVersion == 0xffffffffu) {
        r.error = "wrapper read failed";
        return r;
    }
    const uint32_t fw = seRd(geni::kFwRevision);
    const auto dec = geni::decodeFwRevision(fw);
    r.fwProto = dec.protocol;
    r.fwVer = dec.version;
    r.ifDisable = seRd(geni::kIfDisable);
    const auto tx = geni::decodeFifo(seRd(geni::kHwParam0), qupVersion);
    const auto rx = geni::decodeFifo(seRd(geni::kHwParam1), qupVersion);
    r.txFifoDepth = tx.depth;
    r.txFifoWidth = tx.widthBits;
    r.rxFifoDepth = rx.depth;
    r.rxFifoWidth = rx.widthBits;
    if (dec.protocol != kProtoSpi) {
        r.error = "not SPI protocol";
        return r;
    }
    if (!quiesceSpi4(false, seRd, seWr, nowUs)) {
        r.quiesceFailed = true;
        r.error = "quiesce failed";
        return r;
    }
    seWr(geni::kGsiEventEn, 0u);
    r.gsiEventEn = seRd(geni::kGsiEventEn);
    if (r.gsiEventEn != 0u) {
        r.error = "gsi event en locked";
        return r;
    }
    seWr(geni::kMIrqClear, 0xffffffffu);
    seWr(geni::kSIrqClear, 0xffffffffu);
    seWr(kDmaTxIrqClr, 0xffffffffu);
    seWr(kDmaRxIrqClr, 0xffffffffu);
    seWr(geni::kCgcCtrl, seRd(geni::kCgcCtrl) | geni::kDefaultCgc);
    seWr(geni::kDmaGeneralCfg, seRd(geni::kDmaGeneralCfg) | geni::kDmaCgcOn);
    seWr(geni::kOutputCtrl, geni::kDefaultOutputCtrl);
    seWr(geni::kForceDefault, 1u);
    seWr(geni::kSeIrqEn, 0u);
    // qcom-geni-se.c:416-423: disable M_CMD_DONE and FIFO irqs in SE-DMA mode.
    seWr(geni::kMIrqEn, geni::kMCommonIrqs);
    seWr(geni::kSIrqEn, 0u);
    seWr(geni::kDmaModeEn, seRd(geni::kDmaModeEn) | geni::kDmaModeOn);
    r.dmaModeEn = seRd(geni::kDmaModeEn);
    if (!(r.dmaModeEn & geni::kDmaModeOn)) {
        r.error = "dma mode rejected";
        return r;
    }
    seWr(kDmaTxIrqSet, kDmaIrqEnable);
    seWr(kDmaRxIrqSet, kDmaIrqEnable);
    seWr(geni::kTxPack0, kSpiPack0);
    seWr(geni::kTxPack1, kSpiPack1);
    seWr(geni::kRxPack0, kSpiPack0);
    seWr(geni::kRxPack1, kSpiPack1);
    seWr(geni::kByteGran, kSpiByteGran);
    // SPI mode 0 (CPOL=0, CPHA=0), CS0 active-low, no loopback, no CS toggle between words.
    seWr(kSpiCpha, 0u);
    seWr(kSpiCpol, 0u);
    seWr(kSpiLoopback, 0u);
    seWr(kSpiDemuxOutInv, 0u);
    seWr(kSpiDemuxSel, 0u);
    seWr(kSpiTransCfg, 0u);
    seWr(kSpiWordLen, kSpiWordLen8);
    seWr(kSpiPrePostDly, 0u);
    seWr(kSpiDelayCnt, 0u);
    r.clock = planSpiClock(maxHz, dfsRates, dfsCount);
    if (!r.clock.ok) {
        r.error = r.clock.why;
        return r;
    }
    seWr(geni::kClkSel, r.clock.clkSel & 7u);
    seWr(geni::kSerMClkCfg, r.clock.serMClkCfg);
    if ((seRd(geni::kClkSel) & 7u) != (r.clock.clkSel & 7u) || seRd(geni::kSerMClkCfg) != r.clock.serMClkCfg) {
        r.error = "clock readback mismatch";
        return r;
    }
    r.ok = true;
    return r;
}

struct Spi4XferState {
    bool active = false, needRx = false, txDone = false, rxDone = false;
    bool done = false, failed = false;
    uint32_t mBits = 0, sBits = 0, txBits = 0, rxBits = 0;
    uint32_t spurious = 0;
    void arm(bool rx) {
        active = true;
        needRx = rx;
        txDone = rxDone = done = failed = false;
        mBits = sBits = txBits = rxBits = 0;
    }
};

struct Spi4IrqAction {
    bool wake = false, disableSeIrq = false;
    uint32_t mClr = 0, sClr = 0, txClr = 0, rxClr = 0;
};

// spi-geni-qcom.c:1051-1071: SE-DMA completes strictly on TX_DMA_DONE and (if RX) RX_DMA_DONE.
inline Spi4IrqAction spi4IrqStep(Spi4XferState &st, uint32_t mStat, uint32_t sStat, uint32_t txStat, uint32_t rxStat) {
    using namespace spi4hw;
    Spi4IrqAction act{false, false, mStat, sStat, txStat, rxStat};
    if (!st.active) {
        ++st.spurious;
        act.disableSeIrq = true;
        return act;
    }
    st.mBits |= mStat;
    st.sBits |= sStat;
    st.txBits |= txStat;
    st.rxBits |= rxStat;
    if ((txStat & kDmaBusError) || (rxStat & kDmaBusError) || (mStat & kMErrorMask)) st.failed = true;
    if (txStat & kDmaDone) st.txDone = true;
    if (rxStat & kDmaDone) st.rxDone = true;
    const bool allDone = st.txDone && (!st.needRx || st.rxDone);
    if (st.failed || allDone) {
        st.done = allDone && !st.failed;
        st.active = false;
        act.disableSeIrq = true;
        act.wake = true;
    }
    return act;
}

inline void formatTouchSmmu(uint32_t sid, const TouchSmmuPlan &p, char *out, size_t size) {
    if (!size) return;
    if (p.error) {
        snprintf(out, size, "sid=%#x err=\"%s\" groups=%u banks=%u firstS1=%u freeSlots=%u freeS1=%u matches=%u",
                 sid, p.error, p.base.groups, p.base.banks, p.firstS1, p.freeSlots, p.freeS1Banks, p.matches);
        return;
    }
    snprintf(out, size,
             "sid=%#x groups=%u banks=%u firstS1=%u freeSlots=%u freeS1=%u matches=%u slot=%u bank=%u reuse=%u old=%#x/%#x",
             sid, p.base.groups, p.base.banks, p.firstS1, p.freeSlots, p.freeS1Banks,
             p.matches, p.base.slot, p.base.bank, p.base.reuse ? 1u : 0u, p.oldSmr, p.oldS2cr);
}

inline void formatSpi4Status(const Spi4VoteState &vs, const Spi4ConfigResult &cfg, uint32_t qupVer,
                             const uint32_t pinMux[4], char *out, size_t size) {
    if (!size) return;
    char after[16];
    if (vs.voteAfterValid) snprintf(after, sizeof(after), "%#x", vs.voteAfter);
    else snprintf(after, sizeof(after), "unk");
    const char *err = cfg.error ? cfg.error : (vs.error ? vs.error : "none");
    snprintf(out, size,
             "ok=%u err=\"%s\" vote=%#x/%s/+%#x v2=%#x rest=%u mux=%u,%u,%u,%u "
             "qup=%#x proto=%u.%u ifdis=%u tx=%ux%u rx=%ux%u dma=%#x gsi=%#x csel=%u div=%u src=%u hz=%u",
             cfg.ok ? 1u : 0u, err,
             vs.voteBefore, after, vs.votesAdded, vs.vote2Before, vs.clockRestored ? 1u : 0u,
             pinMux[0], pinMux[1], pinMux[2], pinMux[3],
             qupVer, cfg.fwProto, cfg.fwVer, cfg.ifDisable,
             cfg.txFifoDepth, cfg.txFifoWidth, cfg.rxFifoDepth, cfg.rxFifoWidth,
             cfg.dmaModeEn, cfg.gsiEventEn,
             cfg.clock.clkSel, cfg.clock.divider, cfg.clock.sourceHz, cfg.clock.actualHz);
}

}  // namespace erhaitouch
