// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for Stage 2 QUPv3_1 SE4 (SPI4) SE-DMA logic, SMMU planning/unwind,
// GCC wrap1/s4 voting, and NT36536 custom transport wire format (Refs #1130).
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <vector>
#include "TouchSpiDmaLogic.h"

struct touch_spi {
    struct WireOp {
        bool hasRx = false;
        std::vector<uint8_t> tx;
        std::vector<uint8_t> rx;
    };
    std::vector<WireOp> ops;
    std::vector<uint8_t> nextRx;
    bool failed = false;
    unsigned failAt = ~0u;
    unsigned calls = 0;
    unsigned sleptMs = 0;
};

static inline void nt36536_bus_tx(struct touch_spi *spi, const uint8_t *tx, unsigned size) {
    if (spi->failed) return;
    if (++spi->calls == spi->failAt) { spi->failed = true; return; }
    touch_spi::WireOp op;
    op.tx.assign(tx, tx + size);
    spi->ops.push_back(std::move(op));
}
static inline void nt36536_bus_txrx(struct touch_spi *spi, const uint8_t *tx, uint8_t *rx, unsigned size) {
    if (spi->failed) return;
    if (++spi->calls == spi->failAt) { spi->failed = true; return; }
    touch_spi::WireOp op;
    op.hasRx = true;
    op.tx.assign(tx, tx + size);
    op.rx.resize(size, 0);
    for (unsigned i = 0; i < size && i < spi->nextRx.size(); ++i) rx[i] = op.rx[i] = spi->nextRx[i];
    spi->ops.push_back(std::move(op));
}
static inline void nt36536_bus_write_reg(struct touch_spi *spi, uint8_t cmd, const uint8_t *data, unsigned size) {
    if (spi->failed) return;
    if (++spi->calls == spi->failAt) { spi->failed = true; return; }
    touch_spi::WireOp op;
    op.tx.push_back(cmd);
    op.tx.insert(op.tx.end(), data, data + size);
    spi->ops.push_back(std::move(op));
}
static inline void nt36536_bus_read_reg(struct touch_spi *spi, uint8_t cmd, uint8_t *data, unsigned size) {
    if (spi->failed) return;
    if (++spi->calls == spi->failAt) { spi->failed = true; return; }
    touch_spi::WireOp op;
    op.hasRx = true;
    op.tx.push_back(cmd);
    op.tx.push_back(0);
    op.tx.resize(2 + size, 0);
    for (unsigned i = 0; i < size; ++i) {
        const uint8_t v = i < spi->nextRx.size() ? spi->nextRx[i] : 0;
        data[i] = v;
        op.rx.push_back(v);
    }
    spi->ops.push_back(std::move(op));
}

#define NT36536_CUSTOM_TRANSPORT 1
#include "Nt36536Protocol.h"

using namespace erhaitouch;

namespace {
struct FakeGcc {
    uint32_t vote = 0x400007ffu;
    uint32_t vote2 = 0x00010000u;  // wrap1_s7 (BIT(16)) held in live OPD2413 v2=0xf1049f
    uint32_t cbcr[5] = {0x80000002u, 0x80000002u, 0x80000000u, 0x80000000u, 0x80000000u};
    bool lockOk = true;
    bool failRestoreLock = false;
    bool failVoteRead = false;
    bool failVote2Read = false;
    bool failRestoreRead = false;
    bool stickCbcrOff = false;
    bool stickVoteClear = false;
    uint64_t tUs = 0;
    unsigned voteReads = 0;

    uint32_t rd(uint32_t off) {
        if (off == spi4hw::kVoteReg) {
            ++voteReads;
            if (failVoteRead || (failRestoreRead && voteReads >= 4)) return 0xffffffffu;
            return vote;
        }
        if (off == spi4hw::kVote2Reg) {
            if (failVote2Read) return 0xffffffffu;
            return vote2;
        }
        for (unsigned i = 0; i < 5; ++i)
            if (off == spi4hw::kBranchCbcr[i]) return cbcr[i];
        return 0;
    }
    void wr(uint32_t off, uint32_t val) {
        if (off == spi4hw::kVoteReg) {
            if (stickVoteClear) { vote |= val; return; }
            vote = val;
            if (!stickCbcrOff && (vote & spi4hw::kEngineVoteBit)) {
                cbcr[2] = cbcr[3] = cbcr[4] = 0u;
            }
        }
    }
    bool lock(bool take) {
        if (!take) return true;
        return lockOk && !(failRestoreLock && voteReads >= 2);
    }
    uint64_t nowUs() { tUs += 50; return tUs; }
};

void testClockPlan() {
    const uint32_t liveDfs[8] = {19200000, 32000000, 48000000, 61440000, 64000000, 96000000, 100000000, 120000000};
    auto p = planSpiClock(12000000u, liveDfs, 8);
    assert(p.ok && p.clkSel == 2u && p.sourceHz == 48000000u && p.divider == 4u && p.actualHz == 12000000u);
    assert(p.serMClkCfg == (geni::kSerClkEnable | (4u << geni::kClkDivShift)));

    auto p10 = planSpiClock(10000000u, liveDfs, 8);
    assert(p10.ok && p10.clkSel == 6u && p10.divider == 10u && p10.actualHz == 10000000u);

    auto p9 = planSpiClock(9700000u, liveDfs, 8);
    assert(p9.ok && p9.actualHz <= 9700000u && p9.actualHz == 9600000u);

    assert(!planSpiClock(0, liveDfs, 8).ok);
    assert(!planSpiClock(12000000u, nullptr, 8).ok);
    assert(!planSpiClock(12000000u, liveDfs, 0).ok);
    const uint32_t huge[1] = {600000000u};
    assert(!planSpiClock(1000u, huge, 1).ok);  // divider > 0xfff
    assert(decodeWrap1RcgRate(0, 0, 0) == 19200000u);
    assert(decodeWrap1RcgRate((1u << 8) | 24u, 0, 0) == 48000000u);
    assert(decodeWrap1RcgRate((6u << 8) | 1u, 0, 0) == 300000000u);
}

void testVotes() {
    // Live OPD2413: 0x52010 holds qspi_ref (BIT(29)), so off drops only s4 (BIT(26)).
    {
        FakeGcc g;
        Spi4VoteState vs;
        assert(spi4VotesOn(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                           [&](bool t) { return g.lock(t); }, [&] { return g.nowUs(); }));
        assert(vs.cbcrReady && vs.votesAdded == 0x043c0000u);
        assert((g.vote & 0x043c0000u) == 0x043c0000u);
        assert(spi4VotesOff(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                            [&](bool t) { return g.lock(t); }));
        assert(vs.clockRestored && vs.votesAdded == 0u);
        assert(g.vote == 0x403c07ffu);  // wrap_vote_bits preserved because qspi_ref is set
        // Repeated off is a no-op.
        assert(spi4VotesOff(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                            [&](bool t) { return g.lock(t); }));
    }
    // Sibling in 0x52008 (s0 = BIT(22)) preserves wrap_vote_bits.
    {
        FakeGcc g;
        g.vote = 0x00400000u;
        g.vote2 = 0u;
        Spi4VoteState vs;
        assert(spi4VotesOn(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                           [&](bool t) { return g.lock(t); }, [&] { return g.nowUs(); }));
        assert(spi4VotesOff(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                            [&](bool t) { return g.lock(t); }));
        assert(g.vote == 0x007c0000u);
    }
    // No sibling in either register -> drops both s4 and wrap_vote_bits.
    {
        FakeGcc g;
        g.vote = 0x000007ffu;
        g.vote2 = 0u;
        Spi4VoteState vs;
        assert(spi4VotesOn(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                           [&](bool t) { return g.lock(t); }, [&] { return g.nowUs(); }));
        assert(spi4VotesOff(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                            [&](bool t) { return g.lock(t); }));
        assert(g.vote == 0x000007ffu);
    }
    // Failed spi4VotesOff preserves votesAdded across subsequent spi4VotesOn so votes never leak.
    {
        FakeGcc g;
        g.vote = 0x000007ffu;
        g.vote2 = 0u;
        Spi4VoteState vs;
        assert(spi4VotesOn(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                           [&](bool t) { return g.lock(t); }, [&] { return g.nowUs(); }));
        assert(vs.votesAdded == 0x043c0000u);
        g.failRestoreLock = true;
        assert(!spi4VotesOff(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                             [&](bool t) { return g.lock(t); }));
        assert(vs.votesAdded == 0x043c0000u);
        g.failRestoreLock = false;
        assert(spi4VotesOn(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                           [&](bool t) { return g.lock(t); }, [&] { return g.nowUs(); }));
        assert(vs.votesAdded == 0x043c0000u);
        assert(spi4VotesOff(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                            [&](bool t) { return g.lock(t); }));
        assert(vs.votesAdded == 0u && g.vote == 0x000007ffu);
    }
    // 0xffffffff guards on vote, vote2, CBCR, and restore reads.
    {
        FakeGcc g; g.failVoteRead = true; Spi4VoteState vs;
        assert(!spi4VotesOn(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                            [&](bool t) { return g.lock(t); }, [&] { return g.nowUs(); }));
        assert(!vs.voteAfterValid);
        char buf[320];
        uint32_t mux[4] = {0, 0, 0, 0};
        Spi4ConfigResult cfg{};
        formatSpi4Status(vs, cfg, 0x40000000u, mux, buf, sizeof(buf));
        assert(strstr(buf, "/unk/") != nullptr);
    }
    {
        FakeGcc g; g.failVote2Read = true; Spi4VoteState vs;
        assert(!spi4VotesOn(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                            [&](bool t) { return g.lock(t); }, [&] { return g.nowUs(); }));
    }
    {
        FakeGcc g; g.stickCbcrOff = true; Spi4VoteState vs;
        assert(!spi4VotesOn(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                            [&](bool t) { return g.lock(t); }, [&] { return g.nowUs(); }));
        assert(strcmp(vs.error, "cbcr poll timeout") == 0);
        assert(vs.clockRestored && (g.vote & spi4hw::kEngineVoteBit) == 0);
    }
    {
        FakeGcc g; g.failRestoreRead = true; Spi4VoteState vs;
        assert(spi4VotesOn(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                           [&](bool t) { return g.lock(t); }, [&] { return g.nowUs(); }));
        assert(!spi4VotesOff(vs, [&](uint32_t o) { return g.rd(o); }, [&](uint32_t o, uint32_t v) { g.wr(o, v); },
                             [&](bool t) { return g.lock(t); }));
        assert(!vs.voteAfterValid && !vs.clockRestored);
    }
    assert(!spi4BranchReady(0xffffffffu, true, true));
    assert(!spi4BranchReady(0x80000002u, true, false));
    assert(spi4BranchReady(0x80000002u, true, true));
    assert(!spi4BranchReady(0x80000002u, false, true));
    assert(spi4BranchReady(0x00000000u, false, false));
}

struct FakeSe {
    uint32_t regs[0x1000 / 4]{};
    uint64_t tUs = 0;
    bool gsiLocked = false;
    bool dmaRejected = false;
    bool clkMismatch = false;
    bool cancelWorks = true;
    bool abortWorks = true;
    bool resetWorks = true;
    unsigned cancels = 0, aborts = 0, txResets = 0, rxResets = 0;

    FakeSe() {
        regs[geni::kFwRevision / 4] = (spi4hw::kProtoSpi << 8) | 2u;
        regs[geni::kIfDisable / 4] = geni::kFifoIfDisable;
        regs[geni::kHwParam0 / 4] = (32u << 24) | (16u << 16);
        regs[geni::kHwParam1 / 4] = (32u << 24) | (16u << 16);
        regs[geni::kGsiEventEn / 4] = 0xfu;
    }
    uint32_t rd(uint32_t off) const { return regs[off / 4]; }
    void wr(uint32_t off, uint32_t val) {
        if (off == geni::kGsiEventEn && gsiLocked) return;
        if (off == geni::kDmaModeEn && dmaRejected) return;
        if (off == geni::kSerMClkCfg && clkMismatch) { regs[off / 4] = val ^ 0x10u; return; }
        if (off == geni::kMCmdCtrl) {
            if (val & geni::kCmdCancel) {
                ++cancels;
                if (cancelWorks) {
                    regs[geni::kMIrqStatus / 4] |= geni::kIrqCmdCancel;
                    regs[geni::kGeniStatus / 4] &= ~geni::kMCmdActive;
                }
            }
            if (val & geni::kCmdAbort) {
                ++aborts;
                if (abortWorks) regs[geni::kGeniStatus / 4] &= ~geni::kMCmdActive;
            }
            return;
        }
        if (off == geni::kMIrqClear) { regs[geni::kMIrqStatus / 4] &= ~val; return; }
        if (off == geni::kSIrqClear) { regs[geni::kSIrqStatus / 4] &= ~val; return; }
        if (off == spi4hw::kDmaTxIrqClr) { regs[spi4hw::kDmaTxIrqStat / 4] &= ~val; return; }
        if (off == spi4hw::kDmaRxIrqClr) { regs[spi4hw::kDmaRxIrqStat / 4] &= ~val; return; }
        if (off == spi4hw::kDmaTxReset && val) {
            ++txResets;
            if (resetWorks) {
                regs[spi4hw::kDmaTxIrqStat / 4] |= spi4hw::kDmaResetDone;
                regs[spi4hw::kDmaDebug0 / 4] &= ~spi4hw::kDmaTxActive;
            }
            return;
        }
        if (off == spi4hw::kDmaRxReset && val) {
            ++rxResets;
            if (resetWorks) {
                regs[spi4hw::kDmaRxIrqStat / 4] |= spi4hw::kDmaResetDone;
                regs[spi4hw::kDmaDebug0 / 4] &= ~spi4hw::kDmaRxActive;
            }
            return;
        }
        regs[off / 4] = val;
    }
    uint64_t nowUs() { tUs += 1000; return tUs; }
};

void testConfigureAndQuiesce() {
    const uint32_t dfs[8] = {19200000, 32000000, 48000000, 61440000, 64000000, 96000000, 100000000, 120000000};
    {
        FakeSe se;
        auto r = configureSpi4Dma(12000000u, dfs, 8, 0x40000000u,
                                  [&](uint32_t o) { return se.rd(o); },
                                  [&](uint32_t o, uint32_t v) { se.wr(o, v); },
                                  [&] { return se.nowUs(); });
        assert(r.ok && r.clock.clkSel == 2u && r.clock.actualHz == 12000000u);
        assert(se.rd(geni::kGsiEventEn) == 0u);
        assert(se.rd(geni::kDmaModeEn) & geni::kDmaModeOn);
        assert(se.rd(geni::kTxPack0) == 0x0007f8feu && se.rd(geni::kTxPack1) == 0x000ffefeu);
        assert(se.rd(geni::kRxPack0) == 0x0007f8feu && se.rd(geni::kRxPack1) == 0x000ffefeu);
        assert(se.rd(geni::kByteGran) == 0u);
        assert(se.rd(spi4hw::kSpiWordLen) == 4u);
        assert(se.rd(spi4hw::kSpiCpha) == 0u && se.rd(spi4hw::kSpiCpol) == 0u && se.rd(spi4hw::kSpiTransCfg) == 0u);
        assert(se.rd(geni::kSeIrqEn) == 0u && se.rd(geni::kSIrqEn) == 0u);
        assert(se.rd(geni::kMIrqEn) == geni::kMCommonIrqs);
        assert(spi4hw::kSpiFullDuplex == 3u);
        assert(se.rd(spi4hw::kDmaTxIrqSet) == 0x7u);
        assert(se.rd(spi4hw::kDmaRxIrqSet) == 0x7u);
        assert(se.rd(geni::kClkSel) == 2u && se.rd(geni::kSerMClkCfg) == 0x41u);
    }
    // TZ-locked SE_GSI_EVENT_EN.
    {
        FakeSe se; se.gsiLocked = true;
        auto r = configureSpi4Dma(12000000u, dfs, 8, 0x40000000u,
                                  [&](uint32_t o) { return se.rd(o); },
                                  [&](uint32_t o, uint32_t v) { se.wr(o, v); },
                                  [&] { return se.nowUs(); });
        assert(!r.ok && strcmp(r.error, "gsi event en locked") == 0);
    }
    // DMA mode rejected, wrong protocol, clock mismatch, wrapper read failed.
    {
        FakeSe se; se.dmaRejected = true;
        auto r = configureSpi4Dma(12000000u, dfs, 8, 0x40000000u,
                                  [&](uint32_t o) { return se.rd(o); },
                                  [&](uint32_t o, uint32_t v) { se.wr(o, v); },
                                  [&] { return se.nowUs(); });
        assert(!r.ok && strcmp(r.error, "dma mode rejected") == 0);
    }
    {
        FakeSe se; se.clkMismatch = true;
        auto r = configureSpi4Dma(12000000u, dfs, 8, 0x40000000u,
                                  [&](uint32_t o) { return se.rd(o); },
                                  [&](uint32_t o, uint32_t v) { se.wr(o, v); },
                                  [&] { return se.nowUs(); });
        assert(!r.ok && strcmp(r.error, "clock readback mismatch") == 0);
    }
    {
        FakeSe se; se.regs[geni::kFwRevision / 4] = (2u << 8) | 1u;  // UART
        auto r = configureSpi4Dma(12000000u, dfs, 8, 0x40000000u,
                                  [&](uint32_t o) { return se.rd(o); },
                                  [&](uint32_t o, uint32_t v) { se.wr(o, v); },
                                  [&] { return se.nowUs(); });
        assert(!r.ok && strcmp(r.error, "not SPI protocol") == 0);
    }
    {
        FakeSe se;
        auto r = configureSpi4Dma(12000000u, dfs, 8, 0xffffffffu,
                                  [&](uint32_t o) { return se.rd(o); },
                                  [&](uint32_t o, uint32_t v) { se.wr(o, v); },
                                  [&] { return se.nowUs(); });
        assert(!r.ok && strcmp(r.error, "wrapper read failed") == 0);
    }
    // Quiesce paths: cancel, abort, DMA reset, unquiesceable.
    {
        FakeSe se;
        se.regs[geni::kGeniStatus / 4] = geni::kMCmdActive;
        assert(quiesceSpi4(false, [&](uint32_t o) { return se.rd(o); },
                           [&](uint32_t o, uint32_t v) { se.wr(o, v); }, [&] { return se.nowUs(); }));
        assert(se.cancels == 1 && se.aborts == 0);
    }
    {
        FakeSe se; se.cancelWorks = false;
        se.regs[geni::kGeniStatus / 4] = geni::kMCmdActive;
        assert(quiesceSpi4(false, [&](uint32_t o) { return se.rd(o); },
                           [&](uint32_t o, uint32_t v) { se.wr(o, v); }, [&] { return se.nowUs(); }));
        assert(se.cancels == 1 && se.aborts == 1);
    }
    {
        FakeSe se;
        se.regs[spi4hw::kDmaDebug0 / 4] = spi4hw::kDmaTxActive | spi4hw::kDmaRxActive;
        assert(quiesceSpi4(false, [&](uint32_t o) { return se.rd(o); },
                           [&](uint32_t o, uint32_t v) { se.wr(o, v); }, [&] { return se.nowUs(); }));
        assert(se.txResets == 1 && se.rxResets == 1);
    }
    {
        FakeSe se; se.resetWorks = false;
        assert(!quiesceSpi4(true, [&](uint32_t o) { return se.rd(o); },
                            [&](uint32_t o, uint32_t v) { se.wr(o, v); }, [&] { return se.nowUs(); }));
    }
    // configureSpi4Dma marks quiesceFailed when quiesce fails (so callers halt and pin clocks).
    {
        FakeSe se; se.cancelWorks = false; se.abortWorks = false;
        se.regs[geni::kGeniStatus / 4] = geni::kMCmdActive;
        auto r = configureSpi4Dma(12000000u, dfs, 8, 0x40000000u,
                                  [&](uint32_t o) { return se.rd(o); },
                                  [&](uint32_t o, uint32_t v) { se.wr(o, v); },
                                  [&] { return se.nowUs(); });
        assert(!r.ok && r.quiesceFailed && strcmp(r.error, "quiesce failed") == 0);
    }
}

void testIrqStep() {
    Spi4XferState st;
    // Spurious IRQ when inactive.
    auto a = spi4IrqStep(st, geni::kMCmdDone, 0, spi4hw::kDmaDone, 0);
    assert(!a.wake && a.disableSeIrq && st.spurious == 1 && a.mClr == geni::kMCmdDone && a.txClr == spi4hw::kDmaDone);

    // TX-only completes on txDone without waiting for M_CMD_DONE (spi-geni-qcom.c:1066).
    st.arm(false);
    a = spi4IrqStep(st, 0, 0, spi4hw::kDmaDone, 0);
    assert(a.wake && a.disableSeIrq && st.done && !st.failed && !st.active);

    // TX+RX requires both txDone and rxDone; DMA_EOT alone does NOT satisfy rxDone (spi-geni-qcom.c:1060).
    st.arm(true);
    a = spi4IrqStep(st, 0, 0, spi4hw::kDmaDone, spi4hw::kDmaEot);
    assert(!a.wake && !a.disableSeIrq && st.active);
    a = spi4IrqStep(st, 0, 0, 0, spi4hw::kDmaDone);
    assert(a.wake && a.disableSeIrq && st.done && !st.failed && !st.active);

    // Bus error fails immediately.
    st.arm(true);
    a = spi4IrqStep(st, 0, 0, 0, spi4hw::kDmaBusError);
    assert(a.wake && a.disableSeIrq && st.failed && !st.done && !st.active);

    // M_IRQ error fails immediately.
    st.arm(false);
    a = spi4IrqStep(st, 1u << 2, 0, 0, 0);
    assert(a.wake && a.disableSeIrq && st.failed && !st.done && !st.active);
}

struct FakeSmmu {
    static constexpr uint32_t kSize = 0x100000u;
    std::vector<uint32_t> regs;
    bool blockSmrClear = false;
    bool syncStuck = false;
    unsigned globalSyncs = 0, ctxSyncs = 0;

    FakeSmmu() : regs(kSize / 4u, 0u) {
        using namespace sm8750wifi::iova;
        // Live OPD2413 geometry: 128 groups, 83 banks, firstS1=0, OAS=36-bit (1).
        regs[0] = 0u;
        regs[kIdr0 / 4] = kIdr0S1ts | 128u;
        regs[kIdr1 / 4] = (3u << 28) | (0u << 16) | 83u;  // 16 global pages, firstS1=0, 83 banks
        regs[kIdr2 / 4] = kIdr2Ptfs4k | (1u << 4);
        // Mark banks 1..81 used by other streams, leaving ONLY bank 0 and bank 82 free!
        for (unsigned b = 1; b < 82; ++b) {
            regs[smrOffset(b - 1) / 4] = 0x80000000u | (0x100u + b);
            regs[s2crOffset(b - 1) / 4] = b;
            regs[((16u + b) * 4096u + kCbSctlr) / 4] = kSctlrM;
        }
    }
    uint32_t rd(uint32_t off) const { return regs[off / 4]; }
    void wr(uint32_t off, uint32_t val) {
        using namespace sm8750wifi::iova;
        if (blockSmrClear && off >= 0x800u && off < 0xc00u && val == 0u) return;
        if (off == kTlbGSync) {
            ++globalSyncs;
            regs[kTlbGStatus / 4] = syncStuck ? 1u : 0u;
            return;
        }
        if ((off & 0xfffu) == kCbTlbSync) {
            ++ctxSyncs;
            regs[(off - kCbTlbSync + kCbTlbStatus) / 4] = syncStuck ? 1u : 0u;
            return;
        }
        regs[off / 4] = val;
    }
};

void testSmmu() {
    using namespace sm8750wifi::iova;
    // Live geometry with ONLY banks 0 and 82 free (WifiSmmuWindow.h:198 plan() would return none!).
    {
        FakeSmmu sm;
        auto tp = planTouchSmmu(spi4hw::kWrapperSid, FakeSmmu::kSize, [&](uint32_t o) { return sm.rd(o); });
        assert(!tp.error);
        assert(tp.base.groups == 128u && tp.base.banks == 83u && tp.firstS1 == 0u);
        assert(tp.freeS1Banks == 2u && tp.base.bank == 82u && tp.base.slot == 127u && !tp.base.reuse);

        // Apply, verify, simulate CXSD clearing CB_SCTLR, re-verify fails, re-apply succeeds.
        const uint64_t tablePa = 0x100000000ULL;
        const char *err = apply(tp.base, spi4hw::kWrapperSid, tablePa,
                                [&](uint32_t o) { return sm.rd(o); },
                                [&](uint32_t o, uint32_t v) { sm.wr(o, v); },
                                [] { return false; }, false);
        assert(!err);
        assert(verifyTouchSmmu(tp, spi4hw::kWrapperSid, tablePa, [&](uint32_t o) { return sm.rd(o); }));
        // OPD2413 SM8750 hardware readback: CB_TCR2 sets TBI bits (0x60) and CB_TTBR1_HI echoes ASID (bank<<16).
        sm.wr(tp.base.cb + kCbTcr2, tcr2Window(tp.base.pasize) | 0x60u);
        sm.wr(tp.base.cb + kCbTtbr1Lo + 4u, (tp.base.bank & 0xffu) << 16);
        assert(verifyTouchSmmuMask(tp, spi4hw::kWrapperSid, tablePa, [&](uint32_t o) { return sm.rd(o); }) == 0u);
        assert(verifyTouchSmmu(tp, spi4hw::kWrapperSid, tablePa, [&](uint32_t o) { return sm.rd(o); }));
        // Corrupting non-ASID bits in CB_TTBR1_HI or kTcr2Fields in CB_TCR2 must still fail.
        sm.wr(tp.base.cb + kCbTtbr1Lo + 4u, ((tp.base.bank & 0xffu) << 16) | 1u);
        assert(verifyTouchSmmuMask(tp, spi4hw::kWrapperSid, tablePa, [&](uint32_t o) { return sm.rd(o); }) == (1u << 9));
        sm.wr(tp.base.cb + kCbTtbr1Lo + 4u, 0u);
        // Verify checks TCR2 and MAIR1 too.
        sm.wr(tp.base.cb + kCbMair1, 1u);
        assert(verifyTouchSmmuMask(tp, spi4hw::kWrapperSid, tablePa, [&](uint32_t o) { return sm.rd(o); }) == (1u << 13));
        sm.wr(tp.base.cb + kCbMair1, 0u);
        sm.wr(tp.base.cb + kCbTcr2, 0u);
        assert(verifyTouchSmmuMask(tp, spi4hw::kWrapperSid, tablePa, [&](uint32_t o) { return sm.rd(o); }) == (1u << 5));
        sm.wr(tp.base.cb + kCbTcr2, tcr2Window(tp.base.pasize));

        sm.wr(tp.base.cb + kCbSctlr, 0u);
        assert(!verifyTouchSmmu(tp, spi4hw::kWrapperSid, tablePa, [&](uint32_t o) { return sm.rd(o); }));
        auto tp2 = planTouchSmmu(spi4hw::kWrapperSid, FakeSmmu::kSize, [&](uint32_t o) { return sm.rd(o); });
        assert(!tp2.error && tp2.base.reuse && tp2.base.slot == 127u);

        // Re-apply and unwind new slot (should leave SMR=0).
        assert(!apply(tp.base, spi4hw::kWrapperSid, tablePa,
                      [&](uint32_t o) { return sm.rd(o); },
                      [&](uint32_t o, uint32_t v) { sm.wr(o, v); },
                      [] { return false; }, false));
        assert(unwindTouchSmmu(tp, true, [&](uint32_t o) { return sm.rd(o); },
                               [&](uint32_t o, uint32_t v) { sm.wr(o, v); },
                               [] { return false; }));
        assert(sm.rd(smrOffset(127)) == 0u && !(sm.rd(tp.base.cb + kCbSctlr) & 1u));
        assert(sm.globalSyncs >= 2u && sm.ctxSyncs >= 2u);
    }
    // Bank 0 alone is still found when bank 82 is occupied by TTBR0 != 0.
    {
        FakeSmmu sm;
        sm.regs[((16u + 82u) * 4096u + kCbTtbr0Lo) / 4] = 0x1000u;
        auto tp = planTouchSmmu(spi4hw::kWrapperSid, FakeSmmu::kSize, [&](uint32_t o) { return sm.rd(o); });
        assert(!tp.error && tp.freeS1Banks == 1u && tp.base.bank == 0u);
    }
    // Reused bypass slot must NOT be restored to bypass on unwind.
    {
        FakeSmmu sm;
        sm.regs[smrOffset(100) / 4] = 0x80000000u | spi4hw::kWrapperSid;
        sm.regs[s2crOffset(100) / 4] = 1u << 16;  // bypass
        auto tp = planTouchSmmu(spi4hw::kWrapperSid, FakeSmmu::kSize, [&](uint32_t o) { return sm.rd(o); });
        assert(!tp.error && tp.base.reuse && tp.base.slot == 100u);
        assert(!apply(tp.base, spi4hw::kWrapperSid, 0x100000000ULL,
                      [&](uint32_t o) { return sm.rd(o); },
                      [&](uint32_t o, uint32_t v) { sm.wr(o, v); },
                      [] { return false; }, false));
        assert(unwindTouchSmmu(tp, true, [&](uint32_t o) { return sm.rd(o); },
                               [&](uint32_t o, uint32_t v) { sm.wr(o, v); },
                               [] { return false; }));
        assert(sm.rd(smrOffset(100)) == 0u);
    }
    // Reused legal inactive S1 slot IS restored on unwind.
    {
        FakeSmmu sm;
        sm.regs[smrOffset(100) / 4] = 0x80000000u | spi4hw::kWrapperSid;
        sm.regs[s2crOffset(100) / 4] = 0u;  // S1 bank 0 (M=0)
        sm.regs[cbarOffset(0) / 4] = kCbarStage1;
        sm.regs[cba2rOffset(0) / 4] = 1u;
        auto tp = planTouchSmmu(spi4hw::kWrapperSid, FakeSmmu::kSize, [&](uint32_t o) { return sm.rd(o); });
        assert(!tp.error && tp.base.reuse && tp.base.bank == 82u);
        assert(!apply(tp.base, spi4hw::kWrapperSid, 0x100000000ULL,
                      [&](uint32_t o) { return sm.rd(o); },
                      [&](uint32_t o, uint32_t v) { sm.wr(o, v); },
                      [] { return false; }, false));
        assert(unwindTouchSmmu(tp, true, [&](uint32_t o) { return sm.rd(o); },
                               [&](uint32_t o, uint32_t v) { sm.wr(o, v); },
                               [] { return false; }));
        assert(sm.rd(smrOffset(100)) == (0x80000000u | spi4hw::kWrapperSid));
        assert(sm.rd(s2crOffset(100)) == 0u);
    }
    // Error paths: disabled SCR0, blocked SMR clear, stuck TLB sync.
    {
        FakeSmmu sm; sm.regs[0] = 1u;
        assert(planTouchSmmu(spi4hw::kWrapperSid, FakeSmmu::kSize, [&](uint32_t o) { return sm.rd(o); }).error);
    }
    {
        FakeSmmu sm;
        auto tp = planTouchSmmu(spi4hw::kWrapperSid, FakeSmmu::kSize, [&](uint32_t o) { return sm.rd(o); });
        assert(!tp.error);
        sm.regs[smrOffset(tp.base.slot) / 4] = 0x80000000u | spi4hw::kWrapperSid;
        sm.blockSmrClear = true;
        assert(!unwindTouchSmmu(tp, true, [&](uint32_t o) { return sm.rd(o); },
                                [&](uint32_t o, uint32_t v) { sm.wr(o, v); },
                                [] { return false; }));
    }
    {
        FakeSmmu sm;
        auto tp = planTouchSmmu(spi4hw::kWrapperSid, FakeSmmu::kSize, [&](uint32_t o) { return sm.rd(o); });
        assert(!tp.error);
        sm.syncStuck = true;
        assert(!unwindTouchSmmu(tp, true, [&](uint32_t o) { return sm.rd(o); },
                                [&](uint32_t o, uint32_t v) { sm.wr(o, v); },
                                [] { return true; }));
    }
}

void testCustomTransportProtocol() {
    // Trim read sends 8B {0x04,0..0} and unpacks rx[0], rx[1], rx[2..7].
    {
        touch_spi spi;
        spi.nextRx = {0xaa, 0xbb, 0x15, 0x0e, 0x99, 0x23, 0x65, 0x03};
        nt36536_trim trim{};
        touch_spi_levels lv{0xff, 0xff, 0xff};
        assert(nt36536_read_trim(&spi, &trim, &lv));
        assert(lv.high == 0 && lv.low == 0 && lv.mismatched == 0);
        assert(trim.address_rx == 0xaa && trim.dummy_rx == 0xbb);
        assert(trim.id[0] == 0x15 && trim.id[5] == 0x03);
        const auto &last = spi.ops.back();
        assert(last.hasRx && last.tx.size() == 8 && last.tx[0] == 0x04);
    }
    // Odd-length 1024B write produces 1025B TX-only transfer after 3B page select.
    {
        touch_spi spi;
        std::vector<uint8_t> chunk(1024, 0x5a);
        chunk[0] = 0x11; chunk[1023] = 0xee;
        nt36536_write(&spi, 0x100000u, chunk.data(), 1024);
        assert(spi.ops.size() == 2);
        assert(!spi.ops[0].hasRx && spi.ops[0].tx == std::vector<uint8_t>({0xff, 0x20, 0x00}));
        assert(!spi.ops[1].hasRx && spi.ops[1].tx.size() == 1025 && spi.ops[1].tx[0] == 0x80 &&
               spi.ops[1].tx[1] == 0x11 && spi.ops[1].tx[1024] == 0xee);
    }
    // 65B and 120B reads.
    {
        touch_spi spi;
        spi.nextRx.resize(120, 0x33);
        uint8_t out[120]{};
        nt36536_read(&spi, NT36536_REPORT, out, 65);
        assert(spi.ops.size() == 2 && spi.ops[1].hasRx && spi.ops[1].tx.size() == 67);
        assert(spi.ops[1].tx[0] == (NT36536_REPORT & 0x7f) && out[64] == 0x33 && out[65] == 0);
        spi.ops.clear();
        nt36536_read(&spi, NT36536_REPORT, out, 120);
        assert(spi.ops.size() == 2 && spi.ops[1].hasRx && spi.ops[1].tx.size() == 122 && out[119] == 0x33);
    }
    // Failure short-circuits subsequent calls.
    {
        touch_spi spi;
        spi.failAt = 1;
        uint8_t out[65]{};
        nt36536_read(&spi, NT36536_REPORT, out, 65);
        assert(spi.failed && spi.ops.empty() && spi.calls == 1);
    }
}

void testReportPageCache() {
    ReportPageCache cache;
    assert(cache.shouldSelect() && cache.missCount() == 1 && cache.hitCount() == 0 && cache.resyncCount() == 0);
    cache.markSelected();
    assert(!cache.shouldSelect() && cache.missCount() == 1 && cache.hitCount() == 1);
    cache.onBadChecksum(true);
    assert(cache.resyncCount() == 1);
    assert(cache.shouldSelect() && cache.missCount() == 2);
    cache.onBadChecksum(false);
    assert(cache.resyncCount() == 1);
    cache.markSelected();
    cache.invalidate();
    assert(cache.shouldSelect() && cache.missCount() == 3);

    // Wire check: cached-page read emits ONE transaction (no 3B 0xff page select).
    touch_spi spi;
    spi.nextRx.resize(120, 0x42);
    uint8_t out[120]{};
    nt36536_read_cached_page(&spi, NT36536_REPORT, out, 65);
    assert(spi.ops.size() == 1 && spi.ops[0].hasRx && spi.ops[0].tx.size() == 67 &&
           spi.ops[0].tx[0] == 0x00 && out[64] == 0x42 && out[65] == 0);
    spi.ops.clear();
    nt36536_read_cached_page(&spi, NT36536_REPORT, out, 120);
    assert(spi.ops.size() == 1 && spi.ops[0].hasRx && spi.ops[0].tx.size() == 122 &&
           spi.ops[0].tx[0] == 0x00 && out[119] == 0x42);
}

void testStatsAndFormatting() {
    SpiReadStats st;
    st.record(65, 100);
    st.record(65, 300);
    st.record(120, 500);
    const auto a = st.all.snapshot(), t = st.touch65.snapshot(), p = st.pen120.snapshot();
    assert(a.count == 3 && a.meanUs() == 300 && a.maxUs == 500);
    assert(t.count == 2 && t.meanUs() == 200 && t.maxUs == 300);
    assert(p.count == 1 && p.meanUs() == 500 && p.maxUs == 500);

    // Worst-case nativeStatus line fits well inside 1024 bytes.
    char line[1024];
    int n = snprintf(line, sizeof(line),
                     "published=1 driver=IOHIDEventDriver dispint=1 builtin=1 collection=1 usage=0xd/0x4 "
                     "uuid=4E474F50-4449-5350-0000-000000008750 uuidservice=1 reports=4294967295 sent=4294967295 "
                     "errors=4294967295 dropped=4294967295 downs=4294967295 ups=4294967295 cancels=4294967295 "
                     "palms=4294967295 full=4294967295 maxfingers=10 phase=3 wakes=4294967295 reloads=4294967295 "
                     "skips=4294967295 drained=4294967295 irqlive=1 irqarmed=1 irqlatched=1 gpiolvl=1 intrcfg=0x3ff "
                     "edges=18446744073709551615 badcsum=4294967295 pentype=2 penframes=18446744073709551615 "
                     "penrel=4294967295 penf0=4294967295 penbad=4294967295 pengap=4294967295 penlost=4294967295 "
                     "spi65=18446744073709551615/4294967295/4294967295 spi120=18446744073709551615/4294967295/4294967295 "
                     "spierr=18446744073709551615 page=18446744073709551615/18446744073709551615/4294967295");
    assert(n > 0 && size_t(n) < sizeof(line));
}
}  // namespace

int main() {
    testClockPlan();
    testVotes();
    testConfigureAndQuiesce();
    testIrqStep();
    testSmmu();
    testCustomTransportProtocol();
    testReportPageCache();
    testStatsAndFormatting();
    puts("touch spi4-dma: passed");
    return 0;
}
