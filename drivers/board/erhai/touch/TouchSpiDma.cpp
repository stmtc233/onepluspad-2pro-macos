// SPDX-License-Identifier: BSD-2-Clause-Patent
// IOKit wrapper for QUPv3_1 SE4 (SPI4) SE-DMA transport, GIC SPI 357 IRQ, apps_smmu SID 0xa3,
// and sleep-time clock/pin release (07b + 07c, Refs #1130).
// Register facts: yzddmr6/linux-sm8750@e87020348141086978e542fcd9661fbf4359e82a;
// sleep pin states: OnePlusOSS erhai-oplus-tp-24924.dtsi:194-223.
#include "TouchSpiDma.h"
#include "TouchBoard.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <Sm8750Irq.h>
#include <Sm8750SmmuLock.h>
#include <kern/clock.h>
#include <string.h>

extern "C" volatile uint32_t sm8750_gcc_vote_owner;

namespace erhaitouch {
namespace {
constexpr uint32_t kPage = 4096u;
// sm8750-erhai.dts:2148-2176: GPIO 48(MISO)=6mA(2), 49(MOSI)=4mA(1), 50(CLK)=6mA(2), 51(CS)=4mA(1).
constexpr unsigned kPinDrive[4] = {2u, 1u, 2u, 1u};

uint64_t nowUs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000ull;
}

template <bool Invalidate>
void cacheOp(void *data, size_t size) {
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = 4ull << ((ctr >> 16) & 15u);
    const uintptr_t start = uintptr_t(data) & ~(line - 1u);
    const uintptr_t end = uintptr_t(data) + size;
    for (uintptr_t p = start; p < end; p += line) {
        if (Invalidate) __asm__ volatile("dc ivac, %0" ::"r"(p) : "memory");
        else __asm__ volatile("dc cvac, %0" ::"r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

bool acquireGccVoteLock() {
    const uint64_t deadline = nowUs() + spi4hw::kLockTimeoutUs;
    for (;;) {
        uint32_t expected = 0;
        if (__atomic_compare_exchange_n(&sm8750_gcc_vote_owner, &expected, spi4hw::kGccVoteTag,
                                          false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
            return true;
        if (nowUs() >= deadline) return false;
        // Same spin step as KeyboardUart.cpp:91 around sm8750_gcc_vote_owner.
        IODelay(10);
    }
}

void releaseGccVoteLock() {
    uint32_t expected = spi4hw::kGccVoteTag;
    __atomic_compare_exchange_n(&sm8750_gcc_vote_owner, &expected, 0u, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
}

bool gccVoteLock(bool take) {
    if (take) return acquireGccVoteLock();
    releaseGccVoteLock();
    return true;
}

// armcpu_spi_attach has no detach (Sm8750Irq.h:15), so the GIC context and its lock are immortal.
struct GlobalSpiIrqCtx {
    IOSimpleLock *lock = nullptr;
    TouchSpiDma *owner = nullptr;
    bool attached = false;
    bool live = false;
    sm8750irq::StormGuard strayGuard{};
};
GlobalSpiIrqCtx gSpiIrq{};

void resetStrayGuard() {
    uint64_t window = 0;
    nanoseconds_to_absolutetime(100ull * 1000ull * 1000ull, &window);  // Sm8750Irq.h:337-340 (2000 in 100 ms)
    gSpiIrq.strayGuard = sm8750irq::stormGuard(window, 2000u);
}
}  // namespace

bool TouchSpiDma::Region::open(uint64_t addr, uint32_t bytes) {
    if (va) return true;
    IODeviceMemory *mem = IODeviceMemory::withRange(addr, bytes);
    map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    OSSafeReleaseNULL(mem);
    va = map ? map->getVirtualAddress() : 0;
    return va != 0;
}

void TouchSpiDma::Region::close() {
    OSSafeReleaseNULL(map);
    va = 0;
}

uint32_t TouchSpiDma::Region::rd(uint32_t off) const {
    uint32_t v = 0;
    __asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"(va + off) : "memory");
    return v;
}

void TouchSpiDma::Region::wr(uint32_t off, uint32_t val) {
    __asm__ volatile("str %w0, [%1]\n dsb sy" ::"r"(val), "r"(va + off) : "memory");
}

bool TouchSpiDma::PinState::open(unsigned gpio) {
    if (regs) return true;
    IODeviceMemory *mem = IODeviceMemory::withRange(sm8750irq::tlmm::kBase + uint64_t(gpio) * sm8750irq::tlmm::kStride,
                                                    sm8750irq::tlmm::kStride);
    map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    OSSafeReleaseNULL(mem);
    if (!map) return false;
    regs = reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress());
    ctlBefore = regs[0];
    ioBefore = regs[1] & 2u;
    intrBefore = regs[2];
    return true;
}

void TouchSpiDma::PinState::close() {
    OSSafeReleaseNULL(map);
    regs = nullptr;
}

void TouchSpiDma::PinState::setActive(unsigned drive) {
    if (!regs) return;
    // GPIO48..51 carry SPI4 (mux=1), never an interrupt in this driver.
    regs[2] = intrBefore & ~0x81u;
    // Clear bias(1:0), mux(5:2), drive(8:6), OE(9); select mux=1, bias-disable, requested drive.
    uint32_t ctl = (ctlBefore & ~0x3ffu) | (1u << 2) | (drive << 6);
    if (ctl & (1u << 11)) ctl |= 1u << 12;
    regs[0] = ctl;
    __asm__ volatile("dsb sy" ::: "memory");
}

void TouchSpiDma::PinState::setSleepInput() {
    if (!regs) return;
    // erhai-oplus-tp-24924.dtsi:194-223: GPIO 48..50 input, no pull change from board ctl.
    uint32_t ctl = (ctlBefore & ~0x3ffu);
    if (ctl & (1u << 11)) ctl |= 1u << 12;
    regs[0] = ctl;
    __asm__ volatile("dsb sy" ::: "memory");
}

void TouchSpiDma::PinState::setSleepOutputHigh() {
    if (!regs) return;
    // Preload CS high before enabling GPIO output.
    regs[1] = 2u;
    __asm__ volatile("dsb sy" ::: "memory");
    uint32_t ctl = (ctlBefore & ~0x3ffu) | (1u << 9);
    if (ctl & (1u << 11)) ctl |= 1u << 12;
    regs[0] = ctl;
    __asm__ volatile("dsb sy" ::: "memory");
}

void TouchSpiDma::PinState::restore() {
    if (!regs) return;
    regs[1] = ioBefore;
    regs[0] = ctlBefore;
    regs[2] = intrBefore;
    __asm__ volatile("dsb sy" ::: "memory");
}

void TouchSpiDma::applyActivePins() {
    for (unsigned i = 0; i < 4; ++i) pins[i].setActive(kPinDrive[i]);
    pinsConfigured = true;
}

void TouchSpiDma::applySleepPins() {
    if (!pinsConfigured) return;
    for (unsigned i = 0; i < 3; ++i) pins[i].setSleepInput();
    pins[3].setSleepOutputHigh();
}

void TouchSpiDma::dropDmaBacking() {
    if (dmaMem) {
        dmaMem->complete();
        dmaMem->release();
        dmaMem = nullptr;
        dmaPayload = nullptr;
        tablePa = 0;
    }
}

bool TouchSpiDma::readDfsRates() {
    dfsCount = 0;
    memset(dfsRates, 0, sizeof(dfsRates));
    const uint32_t en = gcc.rd(spi4hw::kEngineRcg + 0x14u);
    if (en == 0xffffffffu) return false;
    if (en & 1u) {
        dfsCount = 8;
        for (unsigned i = 0; i < 8; ++i) {
            const uint32_t cfg = gcc.rd(spi4hw::kEngineRcg + 0x1cu + 4u * i);
            const uint32_t m = gcc.rd(spi4hw::kEngineRcg + 0x5cu + 4u * i);
            const uint32_t negN = gcc.rd(spi4hw::kEngineRcg + 0x9cu + 4u * i);
            dfsRates[i] = decodeWrap1RcgRate(cfg, m, negN);
        }
    } else {
        dfsCount = 1;
        dfsRates[0] = decodeWrap1RcgRate(gcc.rd(spi4hw::kEngineRcg + 0x04u),
                                         gcc.rd(spi4hw::kEngineRcg + 0x08u),
                                         gcc.rd(spi4hw::kEngineRcg + 0x0cu));
    }
    return dfsCount > 0;
}

bool TouchSpiDma::applySmmuGuarded(const TouchSmmuPlan &plan, bool &routeTouched, bool &bankTouched,
                                   bool &unwound, const char *&err) {
    using namespace sm8750wifi::iova;
    auto rd = [this](uint32_t off) { return smmu.rd(off); };
    auto wr = [this](uint32_t off, uint32_t v) { smmu.wr(off, v); };
    const auto &p = plan.base;
    const uint64_t endUs = nowUs() + spi4hw::kTlbSyncTimeoutUs;
    bool slotChanged = false;
    routeTouched = false;
    bankTouched = false;
    unwound = false;
    auto guardedWr = [&](uint32_t off, uint32_t val) {
        if (off == p.cb + kCbSctlr) bankTouched = true;
        if (off == s2crOffset(p.slot)) {
            if (rd(smrOffset(p.slot)) != plan.oldSmr || rd(off) != plan.oldS2cr) {
                slotChanged = true;
                return;
            }
            routeTouched = true;
        } else if (off == smrOffset(p.slot)) {
            if (slotChanged || rd(off) != plan.oldSmr || rd(s2crOffset(p.slot)) != p.bank) {
                slotChanged = true;
                return;
            }
        }
        wr(off, val);
    };
    err = apply(p, spi4hw::kWrapperSid, tablePa, rd, guardedWr, [&] { return nowUs() >= endUs; }, false);
    if (slotChanged) err = "SMMU slot changed during apply";
    if (err && bankTouched && !slotChanged) {
        const uint64_t uEnd = nowUs() + spi4hw::kTlbSyncTimeoutUs;
        unwound = unwindTouchSmmu(plan, routeTouched, rd, wr, [&] { return nowUs() >= uEnd; });
        if (unwound) routeTouched = false;
    }
    return err == nullptr;
}

bool TouchSpiDma::setupSmmu() {
    using namespace sm8750wifi::iova;
    if (!dmaMem) {
        dmaMem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPhysicallyContiguous),
            4u * kPage, 0x0000000ffffff000ULL);
        if (!dmaMem) { lastError = "DMA pages unavailable"; return false; }
        if (dmaMem->prepare() != kIOReturnSuccess) {
            dmaMem->release();
            dmaMem = nullptr;
            lastError = "DMA prepare failed";
            return false;
        }
        IOByteCount span = 0;
        const uint64_t pa = dmaMem->getPhysicalSegment(0, &span, kIOMemoryMapperNone);
        auto *pt = static_cast<uint64_t *>(dmaMem->getBytesNoCopy());
        if (!pt || !pa || (pa % kPage) || span < 4u * kPage || pa > ((1ull << 36) - 4u * kPage)) {
            dropDmaBacking();
            lastError = "DMA pages outside 36-bit range";
            return false;
        }
        bzero(pt, 4u * kPage);
        dmaPayload = reinterpret_cast<uint8_t *>(pt) + 3u * kPage;
        pt[spi4hw::kRxBus >> 30] = tableDesc(pa + kPage);
        pt[512u + ((spi4hw::kRxBus >> 21) & 511u)] = tableDesc(pa + 2u * kPage);
        pt[1024u + ((spi4hw::kRxBus >> 12) & 511u)] = (pa + 3u * kPage) | kLeafRw | 3ull;
        cacheOp<false>(pt, 4u * kPage);
        tablePa = pa;
    }

    auto rd = [this](uint32_t off) { return smmu.rd(off); };
    const char *err = nullptr;
    bool unwound = false;
    bool bankTouched = false;
    {
        // Never nest Sm8750AppsSmmuGuard with sm8750_gcc_vote_owner.
        Sm8750AppsSmmuGuard guard(spi4hw::kSmmuLockTag);
        if (!guard.held) {
            err = "apps SMMU lock timeout";
        } else {
            smmuPlan = planTouchSmmu(spi4hw::kWrapperSid, spi4hw::kSmmuSize, rd);
            formatTouchSmmu(spi4hw::kWrapperSid, smmuPlan, smmuLine, sizeof(smmuLine));
            if (smmuPlan.error) err = smmuPlan.error;
            else applySmmuGuarded(smmuPlan, smmuRouteTouched, bankTouched, unwound, err);
        }
    }
    if (err) {
        lastError = err;
        if (unwound || !bankTouched) dropDmaBacking();
        else halted = true;
        return false;
    }
    smmuInstalled = true;
    return true;
}

bool TouchSpiDma::verifyOrRestoreSmmu() {
    auto rd = [this](uint32_t off) { return smmu.rd(off); };
    const char *err = nullptr;
    bool bankTouched = false, unwound = false;
    uint32_t mismatch = 0;
    {
        Sm8750AppsSmmuGuard guard(spi4hw::kSmmuLockTag);
        if (!guard.held) {
            err = "apps SMMU lock timeout on resume";
        } else if ((mismatch = verifyTouchSmmuMask(smmuPlan, spi4hw::kWrapperSid, tablePa, rd)) == 0u) {
            return true;
        } else {
            IOLog("ErhaiTouch: SPI4 SMMU verify mismatch=%#x (slot=%u bank=%u), attempting restore\n",
                  mismatch, smmuPlan.base.slot, smmuPlan.base.bank);
            // CXSD may reset an idle bank across system sleep: re-plan cleanly with guarded apply/unwind.
            const TouchSmmuPlan fresh = planTouchSmmu(spi4hw::kWrapperSid, spi4hw::kSmmuSize, rd);
            if (fresh.error) {
                err = fresh.error;
            } else {
                bool routeTouched = false;
                if (applySmmuGuarded(fresh, routeTouched, bankTouched, unwound, err)) {
                    // Preserve original boot ownership (oldSmr/oldS2cr/reuse) when CXSD cleared our own SID's bank.
                    if (fresh.base.reuse && fresh.base.slot == smmuPlan.base.slot) {
                        smmuPlan.base.bank = fresh.base.bank;
                        smmuPlan.base.cb = fresh.base.cb;
                    } else {
                        smmuPlan = fresh;
                    }
                    smmuRouteTouched = routeTouched;
                    ++smmuRestores;
                    formatTouchSmmu(spi4hw::kWrapperSid, smmuPlan, smmuLine, sizeof(smmuLine));
                }
            }
        }
    }
    if (err) {
        lastError = err;
        if (bankTouched && !unwound) halted = true;
        return false;
    }
    return true;
}

void TouchSpiDma::irqEntry(void *) {
    if (!gSpiIrq.lock) return;
    bool wake = false;
    TouchSpiDma *self = nullptr;
    IOSimpleLockLock(gSpiIrq.lock);
    self = gSpiIrq.live ? gSpiIrq.owner : nullptr;
    if (self && self->se.va) {
        const uint32_t mStat = self->se.rd(geni::kMIrqStatus);
        const uint32_t sStat = self->se.rd(geni::kSIrqStatus);
        const uint32_t txStat = self->se.rd(spi4hw::kDmaTxIrqStat);
        const uint32_t rxStat = self->se.rd(spi4hw::kDmaRxIrqStat);
        const Spi4IrqAction act = spi4IrqStep(self->xfer, mStat, sStat, txStat, rxStat);
        if (act.mClr) self->se.wr(geni::kMIrqClear, act.mClr);
        if (act.sClr) self->se.wr(geni::kSIrqClear, act.sClr);
        if (act.txClr) self->se.wr(spi4hw::kDmaTxIrqClr, act.txClr);
        if (act.rxClr) self->se.wr(spi4hw::kDmaRxIrqClr, act.rxClr);
        bool disableSe = act.disableSeIrq;
        if (!(mStat | sStat | txStat | rxStat) && gSpiIrq.strayGuard.stray(mach_absolute_time())) {
            (void)armcpu_spi_set_enabled(sm8750irq::intid(spi4hw::kSpiGicSpi), false);
            disableSe = true;
            __atomic_store_n(&self->lastError, "SPI4 stray IRQ storm; halted", __ATOMIC_RELEASE);
            __atomic_store_n(&self->halted, true, __ATOMIC_RELEASE);
            if (self->xfer.active) {
                self->xfer.failed = true;
                self->xfer.active = false;
                wake = true;
            }
        }
        if (disableSe) self->se.wr(geni::kSeIrqEn, 0u);
        if (act.wake) wake = true;
        __atomic_add_fetch(&self->irqCount, 1u, __ATOMIC_RELAXED);
    }
    IOSimpleLockUnlock(gSpiIrq.lock);
    if (wake && self) sm8750irq::kick(&self->irqGen);
}

bool TouchSpiDma::open(IOService *owner, uint32_t maxHz) {
    ownerSvc = owner;
    maxRateHz = maxHz;
    lastError = nullptr;
    if (opened) return true;

    const unsigned gpios[4] = {sm8750touchboard::miso, sm8750touchboard::mosi,
                               sm8750touchboard::clk, sm8750touchboard::cs};
    if (!se.open(spi4hw::kSpiBase, spi4hw::kSpiSize) ||
        !wrapper.open(spi4hw::kWrapperBase, spi4hw::kWrapperSize) ||
        !gcc.open(spi4hw::kGccBase, spi4hw::kGccSize) ||
        !smmu.open(spi4hw::kSmmuBase, spi4hw::kSmmuSize)) {
        lastError = "MMIO map failed";
        close();
        return false;
    }
    for (unsigned i = 0; i < 4; ++i) {
        if (!pins[i].open(gpios[i])) {
            lastError = "TLMM pin map failed";
            close();
            return false;
        }
        bootPinMux[i] = (pins[i].ctlBefore >> 2) & 0xfu;
    }
    if (!gSpiIrq.lock) {
        gSpiIrq.lock = IOSimpleLockAlloc();
        if (!gSpiIrq.lock) {
            lastError = "IOSimpleLock alloc failed";
            close();
            return false;
        }
    }

    auto gccRd = [this](uint32_t off) { return gcc.rd(off); };
    auto gccWr = [this](uint32_t off, uint32_t v) { gcc.wr(off, v); };
    if (!spi4VotesOn(voteState, gccRd, gccWr, gccVoteLock, nowUs)) {
        lastError = voteState.error;
        formatSpi4Status(voteState, cfgResult, qupVersion, bootPinMux, probeLine, sizeof(probeLine));
        publishProperties(owner);
        close();
        return false;
    }

    qupVersion = wrapper.rd(spi4hw::kWrapperHwVer);
    readDfsRates();
    auto seRd = [this](uint32_t off) { return se.rd(off); };
    auto seWr = [this](uint32_t off, uint32_t v) { se.wr(off, v); };
    cfgResult = configureSpi4Dma(maxRateHz, dfsRates, dfsCount, qupVersion, seRd, seWr, nowUs);
    if (!cfgResult.ok) {
        lastError = cfgResult.error;
        if (cfgResult.quiesceFailed) halted = true;
        else spi4VotesOff(voteState, gccRd, gccWr, gccVoteLock);
        formatSpi4Status(voteState, cfgResult, qupVersion, bootPinMux, probeLine, sizeof(probeLine));
        publishProperties(owner);
        close();
        return false;
    }

    if (!setupSmmu()) {
        if (!halted) spi4VotesOff(voteState, gccRd, gccWr, gccVoteLock);
        formatSpi4Status(voteState, cfgResult, qupVersion, bootPinMux, probeLine, sizeof(probeLine));
        publishProperties(owner);
        close();
        return false;
    }

    resetStrayGuard();
    {
        const auto ist = IOSimpleLockLockDisableInterrupt(gSpiIrq.lock);
        gSpiIrq.owner = this;
        gSpiIrq.live = true;
        IOSimpleLockUnlockEnableInterrupt(gSpiIrq.lock, ist);
    }
    if (!gSpiIrq.attached) {
        uint32_t readback = 0;
        uint64_t router = 0;
        const IOReturn rc = armcpu_spi_attach(sm8750irq::intid(spi4hw::kSpiGicSpi), false,
                                              TouchSpiDma::irqEntry, nullptr, &readback, &router);
        if (rc != kIOReturnSuccess) {
            lastError = "armcpu_spi_attach failed";
            formatSpi4Status(voteState, cfgResult, qupVersion, bootPinMux, probeLine, sizeof(probeLine));
            publishProperties(owner);
            close();
            return false;
        }
        gSpiIrq.attached = true;
    } else {
        (void)armcpu_spi_set_enabled(sm8750irq::intid(spi4hw::kSpiGicSpi), true);
    }

    applyActivePins();
    opened = true;
    suspended = false;
    formatSpi4Status(voteState, cfgResult, qupVersion, bootPinMux, probeLine, sizeof(probeLine));
    publishProperties(owner);
    IOLog("ErhaiTouch: SPI4 SE-DMA ready: %s\n", probeLine);
    IOLog("ErhaiTouch: SPI4 SMMU: %s\n", smmuLine);
    return true;
}

bool TouchSpiDma::suspend() {
    if (!opened || suspended || halted) return !halted;
    auto seRd = [this](uint32_t off) { return se.rd(off); };
    auto seWr = [this](uint32_t off, uint32_t v) { se.wr(off, v); };
    auto gccRd = [this](uint32_t off) { return gcc.rd(off); };
    auto gccWr = [this](uint32_t off, uint32_t v) { gcc.wr(off, v); };
    const auto ist = IOSimpleLockLockDisableInterrupt(gSpiIrq.lock);
    se.wr(geni::kSeIrqEn, 0u);
    gSpiIrq.live = false;
    xfer.active = false;
    IOSimpleLockUnlockEnableInterrupt(gSpiIrq.lock, ist);
    if (!quiesceSpi4(false, seRd, seWr, nowUs)) {
        halted = true;
        lastError = "suspend quiesce failed";
        return false;
    }
    applySleepPins();
    const bool offOk = spi4VotesOff(voteState, gccRd, gccWr, gccVoteLock);
    suspended = true;
    ++suspendCount;
    if (!offOk) {
        lastError = voteState.error;
        IOLog("ErhaiTouch: SPI4 clock vote release failed during suspend: %s\n", errorString());
        return false;
    }
    return true;
}

bool TouchSpiDma::resume() {
    if (!opened || halted) return false;
    if (!suspended) return true;
    auto seRd = [this](uint32_t off) { return se.rd(off); };
    auto seWr = [this](uint32_t off, uint32_t v) { se.wr(off, v); };
    auto gccRd = [this](uint32_t off) { return gcc.rd(off); };
    auto gccWr = [this](uint32_t off, uint32_t v) { gcc.wr(off, v); };
    if (!spi4VotesOn(voteState, gccRd, gccWr, gccVoteLock, nowUs)) {
        lastError = voteState.error;
        IOLog("ErhaiTouch: SPI4 resume failed: %s\n", errorString());
        return false;
    }
    if (!verifyOrRestoreSmmu()) {
        if (!halted) spi4VotesOff(voteState, gccRd, gccWr, gccVoteLock);
        IOLog("ErhaiTouch: SPI4 resume failed: %s\n", errorString());
        return false;
    }
    readDfsRates();
    cfgResult = configureSpi4Dma(maxRateHz, dfsRates, dfsCount, qupVersion, seRd, seWr, nowUs);
    if (!cfgResult.ok) {
        lastError = cfgResult.error;
        if (cfgResult.quiesceFailed) halted = true;
        else spi4VotesOff(voteState, gccRd, gccWr, gccVoteLock);
        formatSpi4Status(voteState, cfgResult, qupVersion, bootPinMux, probeLine, sizeof(probeLine));
        IOLog("ErhaiTouch: SPI4 resume failed: %s\n", errorString());
        return false;
    }
    formatSpi4Status(voteState, cfgResult, qupVersion, bootPinMux, probeLine, sizeof(probeLine));
    resetStrayGuard();
    {
        const auto ist = IOSimpleLockLockDisableInterrupt(gSpiIrq.lock);
        gSpiIrq.owner = this;
        gSpiIrq.live = true;
        IOSimpleLockUnlockEnableInterrupt(gSpiIrq.lock, ist);
    }
    applyActivePins();
    suspended = false;
    lastError = nullptr;
    ++resumeCount;
    return true;
}

bool TouchSpiDma::transfer(const uint8_t *tx, uint8_t *rx, unsigned len) {
    if (!opened || suspended || halted || !len || len > spi4hw::kDmaBufHalf) {
        if (!lastError) lastError = halted ? "SPI4 halted" : "SPI4 invalid transfer";
        ++xferErrors;
        return false;
    }
    const bool needRx = rx != nullptr;
    uint8_t *rxBuf = dmaPayload;
    uint8_t *txBuf = dmaPayload + spi4hw::kDmaBufHalf;
    if (tx && tx != txBuf) memcpy(txBuf, tx, len);
    else if (!tx) memset(txBuf, 0, len);
    cacheOp<false>(txBuf, len);
    if (needRx) cacheOp<true>(rxBuf, len);

    const uint32_t seen = sm8750irq::generation(&irqGen);
    se.wr(geni::kMIrqClear, 0xffffffffu);
    se.wr(geni::kSIrqClear, 0xffffffffu);
    se.wr(spi4hw::kDmaTxIrqClr, 0xffffffffu);
    se.wr(spi4hw::kDmaRxIrqClr, 0xffffffffu);
    se.wr(spi4hw::kSpiTxTransLen, len);
    se.wr(spi4hw::kSpiRxTransLen, needRx ? len : 0u);
    se.wr(geni::kMCmd0, (needRx ? spi4hw::kSpiFullDuplex : spi4hw::kSpiTxOnly) << geni::kOpcodeShift);
    if (needRx) {
        se.wr(spi4hw::kDmaRxPtrLo, spi4hw::kRxBus);
        se.wr(spi4hw::kDmaRxPtrHi, 0u);
        se.wr(spi4hw::kDmaRxAttr, 0u);
        se.wr(spi4hw::kDmaRxLen, len);
    }
    se.wr(spi4hw::kDmaTxPtrLo, spi4hw::kTxBus);
    se.wr(spi4hw::kDmaTxPtrHi, 0u);
    se.wr(spi4hw::kDmaTxAttr, spi4hw::kDmaAttrEotBuf);
    se.wr(spi4hw::kDmaTxLen, len);

    const auto ist = IOSimpleLockLockDisableInterrupt(gSpiIrq.lock);
    xfer.arm(needRx);
    se.wr(geni::kSeIrqEn, spi4hw::kSeIrqSpi);
    IOSimpleLockUnlockEnableInterrupt(gSpiIrq.lock, ist);

    ++xferCount;
    const uint64_t deadline = nowUs() + spi4hw::kXferTimeoutUs;
    uint32_t lastSeen = seen;
    bool timedOut = false;
    for (;;) {
        bool active = false;
        const auto s2 = IOSimpleLockLockDisableInterrupt(gSpiIrq.lock);
        active = xfer.active;
        IOSimpleLockUnlockEnableInterrupt(gSpiIrq.lock, s2);
        if (!active) break;
        const uint64_t now = nowUs();
        if (now >= deadline) {
            timedOut = true;
            break;
        }
        const uint32_t remMs = uint32_t((deadline - now + 999ull) / 1000ull);
        sm8750irq::waitFor(&irqGen, lastSeen, remMs ? remMs : 1u);
        lastSeen = sm8750irq::generation(&irqGen);
    }

    bool ok = false;
    const auto s3 = IOSimpleLockLockDisableInterrupt(gSpiIrq.lock);
    se.wr(geni::kSeIrqEn, 0u);
    ok = xfer.done && !xfer.failed && !timedOut;
    xfer.active = false;
    IOSimpleLockUnlockEnableInterrupt(gSpiIrq.lock, s3);

    // Wait for M_CMD to retire before the next transfer writes M_CMD0 (avoids M_CMD_OVERRUN).
    if (ok) {
        while (se.rd(geni::kGeniStatus) & geni::kMCmdActive) {
            if (nowUs() >= deadline) {
                ok = false;
                timedOut = true;
                break;
            }
        }
    }

    if (!ok) {
        ++xferErrors;
        if (timedOut) {
            ++xferTimeouts;
            lastError = "SPI4 transfer timeout";
        } else {
            lastError = "SPI4 DMA or sequencer error";
        }
        auto seRd = [this](uint32_t off) { return se.rd(off); };
        auto seWr = [this](uint32_t off, uint32_t v) { se.wr(off, v); };
        if (!quiesceSpi4(true, seRd, seWr, nowUs)) {
            halted = true;
            lastError = "SPI4 unquiesceable; halted";
        }
        return false;
    }

    if (needRx) {
        const uint32_t rxLenIn = se.rd(spi4hw::kDmaRxLenIn);
        if (rxLenIn != len) {
            ++xferErrors;
            lastError = "SPI4 short RX transfer";
            return false;
        }
        cacheOp<true>(rxBuf, len);
        if (rx != rxBuf) memcpy(rx, rxBuf, len);
    }
    lastError = nullptr;
    return true;
}

bool TouchSpiDma::transferRegWrite(uint8_t cmd, const uint8_t *data, unsigned len) {
    if (len >= spi4hw::kDmaBufHalf || (len && !data)) {
        lastError = len && !data ? "SPI4 null TX buffer" : "TX length exceeds DMA half";
        ++xferErrors;
        return false;
    }
    // Stage directly into txBuf without a 1025B stack buffer (respects -Wframe-larger-than).
    if (!opened || suspended || halted) {
        if (!lastError) lastError = halted ? "SPI4 halted" : "SPI4 unavailable";
        ++xferErrors;
        return false;
    }
    uint8_t *txBuf = dmaPayload + spi4hw::kDmaBufHalf;
    txBuf[0] = cmd;
    if (len) memcpy(txBuf + 1u, data, len);
    return transfer(txBuf, nullptr, len + 1u);
}

bool TouchSpiDma::transferRegRead(uint8_t cmd, uint8_t *data, unsigned len) {
    if (len > spi4hw::kDmaBufHalf - 2u || (len && !data)) {
        lastError = len && !data ? "SPI4 null RX buffer" : "RX length exceeds DMA half";
        ++xferErrors;
        return false;
    }
    if (!opened || suspended || halted) {
        if (!lastError) lastError = halted ? "SPI4 halted" : "SPI4 unavailable";
        ++xferErrors;
        return false;
    }
    const unsigned total = len + 2u;
    uint8_t *rxBuf = dmaPayload;
    uint8_t *txBuf = dmaPayload + spi4hw::kDmaBufHalf;
    memset(txBuf, 0, total);
    txBuf[0] = cmd;
    if (!transfer(txBuf, rxBuf, total)) return false;
    if (len) memcpy(data, rxBuf + 2u, len);
    return true;
}

void TouchSpiDma::publishProperties(IOService *owner) {
    if (!owner) return;
    if (probeLine[0]) owner->setProperty("TouchSpi4Probe", probeLine);
    if (smmuLine[0]) owner->setProperty("TouchSpi4SmmuSurvey", smmuLine);
    owner->setProperty("TouchSpi4Xfers", xferCount, 64);
    owner->setProperty("TouchSpi4Errors", xferErrors, 64);
    owner->setProperty("TouchSpi4Timeouts", xferTimeouts, 64);
    owner->setProperty("TouchSpi4Irqs", irqCount, 64);
    owner->setProperty("TouchSpi4Suspends", uint64_t(suspendCount), 32);
    owner->setProperty("TouchSpi4Resumes", uint64_t(resumeCount), 32);
    owner->setProperty("TouchSpi4SmmuRestores", uint64_t(smmuRestores), 32);
    owner->setProperty("TouchSpi4Halted", halted);
    owner->setProperty("TouchSpi4LastError", errorString());
}

void TouchSpiDma::close() {
    if (gSpiIrq.lock) {
        // Mask at GIC and detach owner before unmapping MMIO or freeing DMA backing.
        if (gSpiIrq.attached && gSpiIrq.owner == this) {
            (void)armcpu_spi_set_enabled(sm8750irq::intid(spi4hw::kSpiGicSpi), false);
            __asm__ volatile("dsb sy" ::: "memory");
        }
        const bool seClocked = se.va && voteState.cbcrReady && !suspended;
        const auto ist = IOSimpleLockLockDisableInterrupt(gSpiIrq.lock);
        if (seClocked) se.wr(geni::kSeIrqEn, 0u);
        if (gSpiIrq.owner == this) {
            gSpiIrq.live = false;
            gSpiIrq.owner = nullptr;
        }
        xfer.active = false;
        IOSimpleLockUnlockEnableInterrupt(gSpiIrq.lock, ist);
        if (seClocked) {
            auto seRd = [this](uint32_t off) { return se.rd(off); };
            auto seWr = [this](uint32_t off, uint32_t v) { se.wr(off, v); };
            if (!quiesceSpi4(false, seRd, seWr, nowUs)) halted = true;
        }
    }
    if (halted) {
        // Hardware may still reference DMA backing or clocks; keep everything pinned.
        opened = false;
        return;
    }
    if (smmuInstalled && smmu.va) {
        bool unwound = false;
        {
            Sm8750AppsSmmuGuard guard(spi4hw::kSmmuLockTag);
            if (guard.held) {
                const uint64_t endUs = nowUs() + spi4hw::kTlbSyncTimeoutUs;
                unwound = unwindTouchSmmu(smmuPlan, smmuRouteTouched,
                                          [this](uint32_t o) { return smmu.rd(o); },
                                          [this](uint32_t o, uint32_t v) { smmu.wr(o, v); },
                                          [&] { return nowUs() >= endUs; });
            }
        }
        if (!unwound) {
            halted = true;
            opened = false;
            return;
        }
        smmuInstalled = false;
        smmuRouteTouched = false;
    }
    if (pinsConfigured) {
        for (auto &p : pins) p.restore();
        pinsConfigured = false;
    }
    if (gcc.va && voteState.votesAdded) {
        spi4VotesOff(voteState,
                     [this](uint32_t o) { return gcc.rd(o); },
                     [this](uint32_t o, uint32_t v) { gcc.wr(o, v); },
                     gccVoteLock);
    }
    dropDmaBacking();
    for (auto &p : pins) p.close();
    se.close();
    wrapper.close();
    gcc.close();
    smmu.close();
    opened = false;
    suspended = false;
}

}  // namespace erhaitouch
