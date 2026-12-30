// SPDX-License-Identifier: BSD-2-Clause-Patent
// IOKit wrapper for QUPv3_1 SE4 (SPI4) SE-DMA transport, GIC SPI 357 IRQ, apps_smmu SID 0xa3,
// and sleep-time clock/pin release (07b + 07c, Refs #1130).
#pragma once
#include <stdint.h>
#include "TouchSpiDmaLogic.h"

class IOService;
class IOBufferMemoryDescriptor;
class IOMemoryMap;

namespace erhaitouch {

class TouchSpiDma {
public:
    bool open(IOService *owner, uint32_t maxHz);
    void close();
    // Strictly idempotent sleep/wake hooks (07c).
    bool suspend();
    bool resume();
    // Full-duplex (rx != nullptr) or TX-only (rx == nullptr) CS-asserted transfer.
    bool transfer(const uint8_t *tx, uint8_t *rx, unsigned len);
    bool transferRegWrite(uint8_t cmd, const uint8_t *data, unsigned len);
    bool transferRegRead(uint8_t cmd, uint8_t *data, unsigned len);

    bool isOpen() const { return opened; }
    bool isSuspended() const { return suspended; }
    bool isHalted() const { return __atomic_load_n(&halted, __ATOMIC_ACQUIRE); }
    bool hasError() const { return __atomic_load_n(&lastError, __ATOMIC_ACQUIRE) != nullptr; }
    const char *errorString() const {
        const char *e = __atomic_load_n(&lastError, __ATOMIC_ACQUIRE);
        return e ? e : "none";
    }
    void publishProperties(IOService *owner);

private:
    struct Region {
        IOMemoryMap *map = nullptr;
        uintptr_t va = 0;
        bool open(uint64_t addr, uint32_t bytes);
        void close();
        uint32_t rd(uint32_t off) const;
        void wr(uint32_t off, uint32_t val);
    };
    struct PinState {
        IOMemoryMap *map = nullptr;
        volatile uint32_t *regs = nullptr;
        uint32_t ctlBefore = 0, ioBefore = 0, intrBefore = 0;
        bool open(unsigned gpio);
        void close();
        void setActive(unsigned drive);
        void setSleepInput();
        void setSleepOutputHigh();
        void restore();
    };

    static void irqEntry(void *ctx);
    bool setupSmmu();
    bool applySmmuGuarded(const TouchSmmuPlan &plan, bool &routeTouched, bool &bankTouched, bool &unwound, const char *&err);
    bool verifyOrRestoreSmmu();
    bool readDfsRates();
    void applyActivePins();
    void applySleepPins();
    void dropDmaBacking();

    IOService *ownerSvc = nullptr;
    Region se{}, wrapper{}, gcc{}, smmu{};
    PinState pins[4]{};  // MISO(48), MOSI(49), CLK(50), CS(51)
    IOBufferMemoryDescriptor *dmaMem = nullptr;
    uint64_t tablePa = 0;
    uint8_t *dmaPayload = nullptr;
    volatile uint32_t irqGen = 0;
    Spi4XferState xfer{};
    Spi4VoteState voteState{};
    Spi4ConfigResult cfgResult{};
    TouchSmmuPlan smmuPlan{};
    uint32_t qupVersion = 0;
    uint32_t bootPinMux[4]{};
    uint32_t dfsRates[8]{};
    unsigned dfsCount = 0;
    uint32_t maxRateHz = 12000000u;
    uint64_t xferCount = 0, xferErrors = 0, xferTimeouts = 0, irqCount = 0;
    uint32_t suspendCount = 0, resumeCount = 0, smmuRestores = 0;
    bool opened = false, suspended = false, halted = false;
    bool smmuInstalled = false, smmuRouteTouched = false;
    bool pinsConfigured = false;
    const char *lastError = nullptr;
    char probeLine[320]{};
    char smmuLine[220]{};
};

}  // namespace erhaitouch
