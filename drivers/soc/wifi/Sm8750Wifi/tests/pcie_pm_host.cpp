// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for Sm8750Wifi's read-only PCIe PM probe and controller-local transition-counter sampler (WifiBringup.h).
#include "WifiBringup.h"
#include "WifiMhi.h"
#include <cstdio>
#include <cstring>
#include <map>
#include <vector>

using namespace sm8750wifi;

static int failures;
#define CHECK(c)                                                                               \
  do {                                                                                         \
    if (!(c)) {                                                                                \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                                 \
      ++failures;                                                                              \
    }                                                                                          \
  } while (0)

namespace {

struct Access {
  unsigned win;
  uint32_t off;
};

struct RegModel {
  std::map<uint64_t, uint32_t> regs;
  std::vector<Access> reads, writes;

  static uint64_t key(unsigned win, uint32_t off) { return (uint64_t(win) << 32) | off; }
  void set(unsigned win, uint32_t off, uint32_t v) { regs[key(win, off)] = v; }
  uint32_t read(unsigned win, uint32_t off)
  {
    reads.push_back({win, off});
    auto it = regs.find(key(win, off));
    return it == regs.end() ? 0u : it->second;
  }
  void write(unsigned win, uint32_t off, uint32_t v, const char *)
  {
    writes.push_back({win, off});
    regs[key(win, off)] = v;
  }
  Hw hw()
  {
    Hw h;
    h.ctx = this;
    h.read = [](void *p, unsigned w, uint32_t o) { return static_cast<RegModel *>(p)->read(w, o); };
    h.write = [](void *p, unsigned w, uint32_t o, uint32_t v, const char *s) {
      static_cast<RegModel *>(p)->write(w, o, v, s);
    };
    return h;
  }
  bool readAtOrAbove(unsigned win, uint32_t minOff) const
  {
    for (const Access &a : reads)
      if (a.win == win && a.off >= minOff) return true;
    return false;
  }
  bool readWindow(unsigned win) const
  {
    for (const Access &a : reads)
      if (a.win == win) return true;
    return false;
  }
  bool readOffset(unsigned win, uint32_t off) const
  {
    for (const Access &a : reads)
      if (a.win == win && a.off == off) return true;
    return false;
  }
};

constexpr uint32_t extHeader(uint16_t id, uint8_t ver, uint16_t next)
{
  return uint32_t(id) | (uint32_t(ver) << 16) | (uint32_t(next) << 20);
}

constexpr uint32_t pcieCapHeader(uint8_t ver)
{
  return 0x10u | (uint32_t(ver) << 16);
}

static void testProbeAndLiveSample()
{
  RegModel m;
  LinkState link;
  link.expCap = 0x70;
  link.endpointCap = 0x70;

  // Root port: PCIe Cap v2 (0x70), AER (0x100) -> VSEC (0x148) -> L1SS (0x1c0).
  m.set(kWinDbi, 0x70, pcieCapHeader(2));
  m.set(kWinDbi, 0x70 + kExpLinkCap, 0x00434c12u);
  m.set(kWinDbi, 0x70 + kExpLinkCtlSta, 0x10220040u);
  m.set(kWinDbi, 0x70 + kExpDevCap2, 0x00000810u);
  m.set(kWinDbi, 0x70 + kExpDevCtl2, 0x00000400u);
  m.set(kWinDbi, 0x100, extHeader(kExtCapAer, 2, 0x148));
  m.set(kWinDbi, 0x148, extHeader(kExtCapVendor, 1, 0x1c0));
  m.set(kWinDbi, 0x1c0, extHeader(kExtCapL1ss, 1, 0));
  m.set(kWinDbi, 0x1c0 + kL1ssCap, 0x00280a1fu);
  m.set(kWinDbi, 0x1c0 + kL1ssCtl1, 0x400a0000u);
  m.set(kWinDbi, 0x1c0 + kL1ssCtl2, 0x00000028u);

  // Endpoint: PCIe Cap v2 (0x70), AER (0x100) -> VSEC (0x160) -> L1SS (0x240).
  m.set(kWinCfg, 0x70, pcieCapHeader(2));
  m.set(kWinCfg, 0x70 + kExpLinkCap, 0x00474c22u);
  m.set(kWinCfg, 0x70 + kExpLinkCtlSta, 0x10220142u);
  m.set(kWinCfg, 0x70 + kExpDevCap2, 0x00000800u);
  m.set(kWinCfg, 0x70 + kExpDevCtl2, 0x00000400u);
  m.set(kWinCfg, 0x100, extHeader(kExtCapAer, 2, 0x160));
  m.set(kWinCfg, 0x160, extHeader(kExtCapVendor, 1, 0x240));
  m.set(kWinCfg, 0x240, extHeader(kExtCapL1ss, 1, 0));
  m.set(kWinCfg, 0x240 + kL1ssCap, 0x003c141fu);
  m.set(kWinCfg, 0x240 + kL1ssCtl1, 0x4014000fu);
  m.set(kWinCfg, 0x240 + kL1ssCtl2, 0x0000003cu);

  m.set(kWinParf, kParfPmCtrl, 0x00000010u);
  m.set(kWinParf, kParfPmStts, 0x00000001u);

  const Hw hw = m.hw();
  PciePmState caps;
  pciePmProbe(hw, link, caps);
  CHECK(caps.valid);
  CHECK(caps.parfPmCtrl == 0x00000010u && caps.parfPmStts == 0x00000001u);
  CHECK(caps.root.expCap == 0x70 && caps.root.expVer == 2 && caps.root.hasDev2);
  CHECK(caps.root.linkCap == 0x00434c12u && caps.root.linkCtlSta == 0x10220040u);
  CHECK(caps.root.devCap2 == 0x00000810u && caps.root.devCtl2 == 0x00000400u);
  CHECK(caps.root.l1ssCapOff == 0x1c0 && caps.root.l1ssCap == 0x00280a1fu);
  CHECK(caps.root.l1ssCtl1 == 0x400a0000u && caps.root.l1ssCtl2 == 0x00000028u);
  CHECK(caps.endpoint.expCap == 0x70 && caps.endpoint.expVer == 2 && caps.endpoint.hasDev2 &&
        caps.endpoint.linkCap == 0x00474c22u);
  CHECK(caps.endpoint.linkCtlSta == 0x10220142u && caps.endpoint.devCap2 == 0x00000800u);
  CHECK(caps.endpoint.l1ssCapOff == 0x240 && caps.endpoint.l1ssCap == 0x003c141fu);
  CHECK(caps.endpoint.l1ssCtl1 == 0x4014000fu && caps.endpoint.l1ssCtl2 == 0x0000003cu);
  CHECK(m.writes.empty());

  // Controller-local counter sampling must touch only kWinMhi at the 5 counter offsets.
  m.reads.clear();
  m.set(kWinMhi, kParfDebugCntL0s, 11u);
  m.set(kWinMhi, kParfDebugCntL1, 22u);
  m.set(kWinMhi, kParfDebugCntL1SubL1, 33u);
  m.set(kWinMhi, kParfDebugCntL1SubL2, 44u);
  m.set(kWinMhi, kParfDebugCntL2, 55u);

  PciePmCounters cnt;
  pciePmSampleCounters(hw, cnt, true);
  CHECK(cnt.live);
  CHECK(cnt.cntL0s == 11u && cnt.cntL1 == 22u && cnt.cntL1Sub1 == 33u && cnt.cntL1Sub2 == 44u && cnt.cntL2 == 55u);
  CHECK(m.reads.size() == 5);
  for (const Access &a : m.reads) CHECK(a.win == kWinMhi);
  CHECK(m.readOffset(kWinMhi, kParfDebugCntL0s) && m.readOffset(kWinMhi, kParfDebugCntL1) &&
        m.readOffset(kWinMhi, kParfDebugCntL1SubL1) && m.readOffset(kWinMhi, kParfDebugCntL1SubL2) &&
        m.readOffset(kWinMhi, kParfDebugCntL2));
  CHECK(!m.readWindow(kWinCfg) && !m.readWindow(kWinDbi) && !m.readWindow(kWinParf));
  CHECK(m.writes.empty());
}

static void testPcieCapVersion1SkipsDev2()
{
  RegModel m;
  m.set(kWinDbi, 0x70, pcieCapHeader(1));
  m.set(kWinDbi, 0x70 + kExpLinkCap, 0x00434c12u);
  m.set(kWinDbi, 0x70 + kExpLinkCtlSta, 0x10220040u);
  m.set(kWinDbi, 0x70 + kExpDevCap2, 0xdeadbeefu);
  m.set(kWinDbi, 0x70 + kExpDevCtl2, 0xdeadbeefu);

  PciePmEnd end;
  pciePmProbeEnd(m.hw(), kWinDbi, 0x70, kDbiExtCapLimit, end);
  CHECK(end.expCap == 0x70 && end.expVer == 1 && !end.hasDev2);
  CHECK(end.devCap2 == 0 && end.devCtl2 == 0);
  CHECK(!m.readOffset(kWinDbi, 0x70 + kExpDevCap2) && !m.readOffset(kWinDbi, 0x70 + kExpDevCtl2));
}

static void testCountersZeroHazardWindows()
{
  // Poisoned/link-down CFG/DBI/PARF/ATU/PHY windows must never be touched by runtime sampling.
  {
    RegModel m;
    m.set(kWinDbi, kPortDebug1, 0);
    m.set(kWinCfg, 0x70 + kExpLinkCtlSta, 0xffffffffu);
    m.set(kWinMhi, kParfDebugCntL0s, 1u);
    m.set(kWinMhi, kParfDebugCntL1, 2u);
    m.set(kWinMhi, kParfDebugCntL1SubL1, 3u);
    m.set(kWinMhi, kParfDebugCntL1SubL2, 4u);
    m.set(kWinMhi, kParfDebugCntL2, 5u);
    PciePmCounters cnt;
    std::memset(&cnt, 0xaa, sizeof cnt);
    pciePmSampleCounters(m.hw(), cnt, true);
    CHECK(cnt.live);
    CHECK(cnt.cntL0s == 1u && cnt.cntL1 == 2u && cnt.cntL1Sub1 == 3u && cnt.cntL1Sub2 == 4u && cnt.cntL2 == 5u);
    CHECK(m.reads.size() == 5);
    CHECK(!m.readWindow(kWinCfg) && !m.readWindow(kWinDbi) && !m.readWindow(kWinParf) &&
          !m.readWindow(kWinAtu) && !m.readWindow(kWinPhy));
    CHECK(m.writes.empty());
  }
  // Absent MHI window: must perform zero reads and clear reused state.
  {
    RegModel m;
    PciePmCounters cnt;
    std::memset(&cnt, 0xaa, sizeof cnt);
    pciePmSampleCounters(m.hw(), cnt, false);
    CHECK(!cnt.live);
    CHECK(cnt.cntL0s == 0 && cnt.cntL1 == 0 && cnt.cntL1Sub1 == 0 && cnt.cntL1Sub2 == 0 && cnt.cntL2 == 0);
    CHECK(m.reads.empty() && m.writes.empty());
  }
  // Null read callback: must perform zero reads and leave live=false.
  {
    Hw hw;
    PciePmCounters cnt;
    std::memset(&cnt, 0xaa, sizeof cnt);
    pciePmSampleCounters(hw, cnt, true);
    CHECK(!cnt.live);
    CHECK(cnt.cntL0s == 0 && cnt.cntL1 == 0 && cnt.cntL1Sub1 == 0 && cnt.cntL1Sub2 == 0 && cnt.cntL2 == 0);
  }
}

static void testRootPortDbiBoundary()
{
  // 0xf0c + 16 = 0xf1c <= 0xf1d (accepted); 0xf10 + 16 = 0xf20 > 0xf1d (rejected); 0xf20 rejected on DBI, accepted on CFG.
  {
    RegModel m;
    m.set(kWinDbi, 0x100, extHeader(kExtCapAer, 2, 0xf0c));
    m.set(kWinDbi, 0xf0c, extHeader(kExtCapL1ss, 1, 0));
    CHECK(findExtCap(m.hw(), kWinDbi, uint16_t(kExtCapL1ss), kL1ssCtl2 + 4, kDbiExtCapLimit) == 0xf0c);
  }
  {
    RegModel m;
    m.set(kWinDbi, 0x100, extHeader(kExtCapAer, 2, 0xf10));
    m.set(kWinDbi, 0xf10, extHeader(kExtCapL1ss, 1, 0));
    CHECK(findExtCap(m.hw(), kWinDbi, uint16_t(kExtCapL1ss), kL1ssCtl2 + 4, kDbiExtCapLimit) == 0);
  }
  {
    RegModel m;
    m.set(kWinDbi, 0x100, extHeader(kExtCapAer, 2, 0xf20));
    m.set(kWinDbi, 0xf20, extHeader(kExtCapL1ss, 1, 0));
    m.set(kWinCfg, 0x100, extHeader(kExtCapAer, 2, 0xf20));
    m.set(kWinCfg, 0xf20, extHeader(kExtCapL1ss, 1, 0));
    const Hw hw = m.hw();
    CHECK(findExtCap(hw, kWinDbi, uint16_t(kExtCapL1ss), kL1ssCtl2 + 4, kDbiExtCapLimit) == 0);
    CHECK(!m.readAtOrAbove(kWinDbi, kDbiExtCapLimit));
    CHECK(findExtCap(hw, kWinCfg, uint16_t(kExtCapL1ss), kL1ssCtl2 + 4, kCfgExtCapLimit) == 0xf20);
  }
}

static void testMalformedExtCapLists()
{
  {
    RegModel m;   // self-loop
    m.set(kWinCfg, 0x100, extHeader(kExtCapAer, 1, 0x100));
    CHECK(findExtCap(m.hw(), kWinCfg, uint16_t(kExtCapL1ss), 16, kCfgExtCapLimit) == 0);
    CHECK(m.reads.size() == 1);
  }
  {
    RegModel m;   // 2-node loop must terminate within kExtCapMaxSteps
    m.set(kWinCfg, 0x100, extHeader(kExtCapAer, 1, 0x140));
    m.set(kWinCfg, 0x140, extHeader(kExtCapVendor, 1, 0x100));
    CHECK(findExtCap(m.hw(), kWinCfg, uint16_t(kExtCapL1ss), 16, kCfgExtCapLimit) == 0);
    CHECK(m.reads.size() == kExtCapMaxSteps);
  }
  {
    RegModel m;   // valid capability at hop 50 (> old 48 limit) must be found
    uint32_t at = 0x100;
    for (unsigned i = 0; i < 50; ++i, at += 4) m.set(kWinCfg, at, extHeader(kExtCapVendor, 1, uint16_t(at + 4)));
    m.set(kWinCfg, at, extHeader(kExtCapL1ss, 1, 0));
    CHECK(findExtCap(m.hw(), kWinCfg, uint16_t(kExtCapL1ss), 16, kCfgExtCapLimit) == at);
  }
  {
    RegModel m;   // misaligned next pointer (0x142) must abort without rounding down to 0x140
    m.set(kWinCfg, 0x100, extHeader(kExtCapAer, 1, 0x142));
    m.set(kWinCfg, 0x140, extHeader(kExtCapL1ss, 1, 0));
    CHECK(findExtCap(m.hw(), kWinCfg, uint16_t(kExtCapL1ss), 16, kCfgExtCapLimit) == 0);
    CHECK(m.reads.size() == 1 && !m.readOffset(kWinCfg, 0x140));
  }
  {
    RegModel m;   // all ones terminates on first read
    m.set(kWinCfg, 0x100, 0xffffffffu);
    CHECK(findExtCap(m.hw(), kWinCfg, uint16_t(kExtCapL1ss), 16, kCfgExtCapLimit) == 0);
    CHECK(m.reads.size() == 1);
  }
  {
    RegModel m;   // all zeros terminates on first read
    CHECK(findExtCap(m.hw(), kWinCfg, uint16_t(kExtCapL1ss), 16, kCfgExtCapLimit) == 0);
    CHECK(m.reads.size() == 1);
  }
  {
    RegModel m;   // intermediate 4-byte header at 0xff8 still chains to valid L1SS at 0x200
    m.set(kWinCfg, 0x100, extHeader(kExtCapAer, 1, 0xff8));
    m.set(kWinCfg, 0xff8, extHeader(kExtCapVendor, 1, 0x200));
    m.set(kWinCfg, 0x200, extHeader(kExtCapL1ss, 1, 0));
    CHECK(findExtCap(m.hw(), kWinCfg, uint16_t(kExtCapL1ss), 16, kCfgExtCapLimit) == 0x200);
  }
  {
    RegModel m;   // target L1SS truncated at 0xff4 (only 12 bytes remain) returns 0
    m.set(kWinCfg, 0x100, extHeader(kExtCapAer, 1, 0xff4));
    m.set(kWinCfg, 0xff4, extHeader(kExtCapL1ss, 1, 0));
    CHECK(findExtCap(m.hw(), kWinCfg, uint16_t(kExtCapL1ss), 16, kCfgExtCapLimit) == 0);
  }
  {
    RegModel m;   // unaligned expCap must be rejected without touching conventional cap bytes
    PciePmEnd end;
    m.set(kWinCfg, 0x100, 0xffffffffu);
    pciePmProbeEnd(m.hw(), kWinCfg, 0x72, kCfgExtCapLimit, end);
    CHECK(end.expCap == 0 && !m.readOffset(kWinCfg, 0x72) && !m.readOffset(kWinCfg, 0x72 + kExpLinkCap));
  }
}

static void testMissingCapabilitiesClearReusedState()
{
  RegModel m;
  m.set(kWinDbi, 0x04, 0xdeadbeefu);
  m.set(kWinDbi, 0x08, 0xdeadbeefu);
  m.set(kWinDbi, 0x0c, 0xdeadbeefu);
  m.set(kWinCfg, 0x04, 0xdeadbeefu);
  m.set(kWinCfg, 0x08, 0xdeadbeefu);
  m.set(kWinCfg, 0x0c, 0xdeadbeefu);
  m.set(kWinDbi, 0x100, 0xffffffffu);
  m.set(kWinCfg, 0x100, 0);

  LinkState link;
  PciePmState caps;
  std::memset(&caps, 0xaa, sizeof caps);
  pciePmProbe(m.hw(), link, caps);
  CHECK(!caps.valid);
  CHECK(caps.root.expCap == 0 && !caps.root.hasDev2 && caps.root.l1ssCapOff == 0 && caps.root.l1ssCap == 0 &&
        caps.root.l1ssCtl1 == 0 && caps.root.l1ssCtl2 == 0);
  CHECK(caps.endpoint.expCap == 0 && !caps.endpoint.hasDev2 && caps.endpoint.l1ssCapOff == 0 &&
        caps.endpoint.l1ssCap == 0 && caps.endpoint.l1ssCtl1 == 0 && caps.endpoint.l1ssCtl2 == 0);
  CHECK(!m.readOffset(kWinDbi, 0x04) && !m.readOffset(kWinDbi, 0x08) && !m.readOffset(kWinDbi, 0x0c));
  CHECK(!m.readOffset(kWinCfg, 0x04) && !m.readOffset(kWinCfg, 0x08) && !m.readOffset(kWinCfg, 0x0c));
}

static void testOutboundBlockerInit()
{
  RegModel m;
  m.set(kWinParf, kParfSysCtrl, 0x00000000u);
  pcieInitOutboundBlocker(m.hw());
  CHECK(m.regs[RegModel::key(kWinParf, kParfEcamBase)] == uint32_t(kDbi));
  CHECK(m.regs[RegModel::key(kWinParf, kParfEcamBaseHi)] == uint32_t(kDbi >> 32));
  CHECK(m.regs[RegModel::key(kWinParf, kParfBlockSlvAxiWrBase)] == 0u);
  CHECK(m.regs[RegModel::key(kWinParf, kParfBlockSlvAxiWrBaseHi)] == 0u);
  CHECK(m.regs[RegModel::key(kWinParf, kParfBlockSlvAxiWrLimit)] == 0xffffffffu);
  CHECK(m.regs[RegModel::key(kWinParf, kParfBlockSlvAxiWrLimitHi)] == 0xffffffffu);
  CHECK(m.regs[RegModel::key(kWinParf, kParfBlockSlvAxiRdBase)] == 0u);
  CHECK(m.regs[RegModel::key(kWinParf, kParfBlockSlvAxiRdBaseHi)] == 0u);
  CHECK(m.regs[RegModel::key(kWinParf, kParfBlockSlvAxiRdLimit)] == 0xffffffffu);
  CHECK(m.regs[RegModel::key(kWinParf, kParfBlockSlvAxiRdLimitHi)] == 0xffffffffu);
  // Must leave OUTBOUND_BLOCKER_EN clear during normal operation.
  CHECK((m.regs[RegModel::key(kWinParf, kParfSysCtrl)] & kParfSysCtrlOutboundBlockerEn) == 0u);
}

static void testOutboundBlockerEnable()
{
  RegModel m;
  m.set(kWinParf, kParfSysCtrl, 0x00003000u);
  pcieEnableOutboundBlocker(m.hw());
  CHECK(m.regs[RegModel::key(kWinParf, kParfSysCtrl)] == (0x00003000u | kParfSysCtrlOutboundBlockerEn));
  CHECK(!m.writes.empty() && m.writes.back().win == kWinParf && m.writes.back().off == kParfSysCtrl);
  // Trailing readback flush on kParfSysCtrl after the write.
  CHECK(!m.reads.empty() && m.reads.back().win == kWinParf && m.reads.back().off == kParfSysCtrl);
}

static void testFlushClear()
{
  // (a) Not in FLUSH_MODE: returns true immediately with zero writes.
  {
    RegModel m;
    m.set(kWinParf, kParfLtssm, kParfLtssmEnable | kLtssmL0);
    CHECK(pcieFlushClear(m.hw()));
    CHECK(m.writes.empty());
  }
  // (b) In FLUSH_MODE with FLUSH_COMPLETED set: clears flush mode and waits for bit to drop.
  {
    struct FlushModel : RegModel {
      unsigned ltssmReads = 0;
      uint32_t readHook(unsigned win, uint32_t off)
      {
        reads.push_back({win, off});
        if (win == kWinParf && off == kParfLtssm) {
          ++ltssmReads;
          return ltssmReads <= 2 ? (kParfLtssmFlushMode | kLtssmL0) : kLtssmL0;
        }
        auto it = regs.find(key(win, off));
        return it == regs.end() ? 0u : it->second;
      }
    } fm;
    fm.set(kWinParf, kParfStatus, kParfStatusFlushCompleted);
    Hw hw = fm.hw();
    hw.ctx = &fm;
    hw.read = [](void *p, unsigned w, uint32_t o) { return static_cast<FlushModel *>(p)->readHook(w, o); };
    hw.udelay = [](void *, unsigned) {};
    CHECK(pcieFlushClear(hw));
    CHECK(fm.writes.size() == 1 && fm.writes[0].win == kWinParf && fm.writes[0].off == kParfLtssm);
    CHECK((fm.regs[RegModel::key(kWinParf, kParfLtssm)] & kParfLtssmSwClearFlush) != 0);
  }
  // (c) Stuck FLUSH_COMPLETED == 0: bounded timeout returns false without writing SW_CLEAR_FLUSH_MODE.
  {
    RegModel m;
    m.set(kWinParf, kParfLtssm, kParfLtssmFlushMode);
    m.set(kWinParf, kParfStatus, 0);
    Hw hw = m.hw();
    hw.udelay = [](void *, unsigned) {};
    CHECK(!pcieFlushClear(hw));
    CHECK(m.writes.empty());
  }
}

static void testDevCapProbedAndPoisonRejected()
{
  RegModel m;
  m.set(kWinDbi, 0x70, pcieCapHeader(2));
  m.set(kWinDbi, 0x70 + kExpDevCap, 0x00000e00u);
  m.set(kWinDbi, 0x70 + kExpLinkCap, 0x00524c23u);
  m.set(kWinDbi, 0x70 + kExpLinkCtlSta, 0x30220008u);
  m.set(kWinDbi, 0x70 + kExpDevCap2, 0x00001c1fu);
  PciePmEnd ok;
  pciePmProbeEnd(m.hw(), kWinDbi, 0x70, kDbiExtCapLimit, ok);
  CHECK(ok.expCap == 0x70 && ok.expVer == 2 && ok.hasDev2 && ok.devCap == 0x00000e00u);

  // Poisoned devCap or linkCap invalidates the capability record and skips dev2 reads.
  m.reads.clear();
  m.set(kWinDbi, 0x70 + kExpDevCap, 0xffffffffu);
  PciePmEnd badDev;
  pciePmProbeEnd(m.hw(), kWinDbi, 0x70, kDbiExtCapLimit, badDev);
  CHECK(badDev.expCap == 0 && badDev.expVer == 0 && !badDev.hasDev2);
  CHECK(!m.readOffset(kWinDbi, 0x70 + kExpDevCap2));

  m.reads.clear();
  m.set(kWinDbi, 0x70 + kExpDevCap, 0x00000e00u);
  m.set(kWinDbi, 0x70 + kExpLinkCap, 0xffffffffu);
  PciePmEnd badLink;
  pciePmProbeEnd(m.hw(), kWinDbi, 0x70, kDbiExtCapLimit, badLink);
  CHECK(badLink.expCap == 0 && badLink.expVer == 0 && !badLink.hasDev2);
  CHECK(!m.readOffset(kWinDbi, 0x70 + kExpDevCap2));
}

static void testL1LatencyCheck()
{
  auto lcap = [](uint32_t el) { return kExpLinkCapAspmL1 | (el << kExpLinkCapL1ElShift); };
  auto dcap = [](uint32_t acc) { return acc << kExpDevCapL1Shift; };
  // 16 us exit <= 16 us acceptable -> OK.
  CHECK(pciePmL1LatencyOk(lcap(4), lcap(3), dcap(4)));
  // 32 us exit > 16 us acceptable -> REJECT.
  CHECK(!pciePmL1LatencyOk(lcap(5), lcap(3), dcap(4)));
  CHECK(!pciePmL1LatencyOk(lcap(3), lcap(5), dcap(4)));
  // encoding 7 = 65 us exit: OK only for acceptable 7 (unlimited), rejected for 6 (64 us).
  CHECK(pciePmL1LatencyOk(lcap(7), lcap(2), dcap(7)));
  CHECK(!pciePmL1LatencyOk(lcap(7), lcap(2), dcap(6)));
  // Poisoned inputs always rejected.
  CHECK(!pciePmL1LatencyOk(0xffffffffu, lcap(2), dcap(7)));
  CHECK(!pciePmL1LatencyOk(lcap(2), 0xffffffffu, dcap(7)));
  CHECK(!pciePmL1LatencyOk(lcap(2), lcap(2), 0xffffffffu));
}

static void testConfigureBootCommonClockAndLtr()
{
  // (a) Happy path: ASPM off EP->RC, CCC EP->RP, retrain + LBMS clear (RW1C safe), LTR RC->EP; L1SS untouched.
  {
    RegModel m;
    LinkState link;
    link.expCap = 0x70;
    link.endpointCap = 0x70;
    const uint32_t rpLcap = 0x00524c23u;   // L1, L1EL=4 (16 us), DLLLARC=1
    const uint32_t epLcap = 0x00424c23u;   // L1, L1EL=4 (16 us), CLKPM=0
    m.set(kWinDbi, 0x70, pcieCapHeader(2));
    m.set(kWinDbi, 0x70 + kExpDevCap, 0x00000e00u);
    m.set(kWinDbi, 0x70 + kExpLinkCap, rpLcap);
    m.set(kWinDbi, 0x70 + kExpLinkCtlSta, 0xf0220003u);   // LABS|LBMS|DLLLA|SLC + L0s|L1
    m.set(kWinDbi, 0x70 + kExpDevCap2, kExpDevCap2Ltr);
    m.set(kWinDbi, 0x70 + kExpDevCtl2, 0u);
    m.set(kWinDbi, 0x100, extHeader(kExtCapL1ss, 1, 0));
    m.set(kWinDbi, 0x100 + kL1ssCtl2, 0x28u);

    m.set(kWinCfg, 0x70, pcieCapHeader(2));
    m.set(kWinCfg, 0x70 + kExpDevCap, 0x00000e00u);
    m.set(kWinCfg, 0x70 + kExpLinkCap, epLcap);
    m.set(kWinCfg, 0x70 + kExpLinkCtlSta, 0xd0220103u);   // LBMS|SLC + CLKREQ_EN|L0s|L1
    m.set(kWinCfg, 0x70 + kExpDevCap2, kExpDevCap2Ltr);
    m.set(kWinCfg, 0x70 + kExpDevCtl2, 0u);
    m.set(kWinCfg, 0x100, extHeader(kExtCapL1ss, 1, 0));
    m.set(kWinCfg, 0x100 + kL1ssCtl2, 0x28u);

    struct BootModel {
      RegModel *m;
      std::vector<std::pair<Access, uint32_t>> wlog;
      uint32_t read(unsigned win, uint32_t off) { return m->read(win, off); }
      void write(unsigned win, uint32_t off, uint32_t v, const char *)
      {
        wlog.push_back({{win, off}, v});
        if ((win == kWinDbi || win == kWinCfg) && off == 0x70 + kExpLinkCtlSta) {
          // Preserve status bits on LinkCtl write; clear RW1C bits when written as 1.
          const uint32_t cur = m->regs[RegModel::key(win, off)];
          const uint32_t sta = (cur & ~kExpLinkCtlMask) & ~(v & 0xc0000000u);
          m->regs[RegModel::key(win, off)] = sta | (v & kExpLinkCtlMask);
          m->writes.push_back({win, off});
          return;
        }
        m->write(win, off, v, "");
      }
    } bm{&m, {}};

    Hw hw;
    hw.ctx = &bm;
    hw.read = [](void *p, unsigned w, uint32_t o) { return static_cast<BootModel *>(p)->read(w, o); };
    hw.write = [](void *p, unsigned w, uint32_t o, uint32_t v, const char *s) {
      static_cast<BootModel *>(p)->write(w, o, v, s);
    };
    hw.msleep = [](void *, unsigned) {};

    PciePmState caps;
    pciePmProbe(hw, link, caps);
    PciePmConfig cfg;
    pciePmConfigureBoot(hw, caps, cfg);

    CHECK(cfg.ccc && cfg.ltr && !cfg.retrainFailed && !cfg.l1 && !cfg.clkPm);
    CHECK(bm.wlog.size() == 9);
    if (bm.wlog.size() == 9) {
      // 1-3: EP CLKREQ off, EP ASPM off, RP ASPM off (upper RW1C bits 0).
      CHECK(bm.wlog[0].first.win == kWinCfg && bm.wlog[0].first.off == 0x70 + kExpLinkCtlSta &&
            (bm.wlog[0].second & ~kExpLinkCtlMask) == 0u && !(bm.wlog[0].second & kExpLinkCtlClkReqEn));
      CHECK(bm.wlog[1].first.win == kWinCfg && bm.wlog[1].first.off == 0x70 + kExpLinkCtlSta &&
            (bm.wlog[1].second & ~kExpLinkCtlMask) == 0u && !(bm.wlog[1].second & kExpLinkCtlAspmMask));
      CHECK(bm.wlog[2].first.win == kWinDbi && bm.wlog[2].first.off == 0x70 + kExpLinkCtlSta &&
            (bm.wlog[2].second & ~kExpLinkCtlMask) == 0u && !(bm.wlog[2].second & kExpLinkCtlAspmMask));
      // 4-5: CCC EP -> RP.
      CHECK(bm.wlog[3].first.win == kWinCfg && (bm.wlog[3].second & kExpLinkCtlCcc));
      CHECK(bm.wlog[4].first.win == kWinDbi && (bm.wlog[4].second & kExpLinkCtlCcc));
      // 6-7: Retrain + LBMS clear (RL cleared, LABS not touched).
      CHECK(bm.wlog[5].first.win == kWinDbi && (bm.wlog[5].second & kExpLinkCtlRl));
      CHECK(bm.wlog[6].first.win == kWinDbi && bm.wlog[6].second == (kExpLinkCtlCcc | kExpLinkStaLbms));
      // 8-9: LTR RC -> EP.
      CHECK(bm.wlog[7].first.win == kWinDbi && bm.wlog[7].first.off == 0x70 + kExpDevCtl2 &&
            (bm.wlog[7].second & kExpDevCtl2LtrEn));
      CHECK(bm.wlog[8].first.win == kWinCfg && bm.wlog[8].first.off == 0x70 + kExpDevCtl2 &&
            (bm.wlog[8].second & kExpDevCtl2LtrEn));
    }
    // LABS (bit 31) remained untouched; L1SS CTL2 stayed 0x28.
    CHECK((m.regs[RegModel::key(kWinDbi, 0x70 + kExpLinkCtlSta)] & (1u << 31)) != 0);
    CHECK(m.regs[RegModel::key(kWinDbi, 0x100 + kL1ssCtl2)] == 0x28u);
    CHECK(m.regs[RegModel::key(kWinCfg, 0x100 + kL1ssCtl2)] == 0x28u);
  }

  // (b) Retrain timeout rolls back CCC, sets retrainFailed, skips LTR, and blocks L1 enable.
  {
    struct StuckModel : RegModel {
      bool triggered = false;
      uint32_t readHook(unsigned win, uint32_t off)
      {
        reads.push_back({win, off});
        if (triggered && win == kWinDbi && off == 0x70 + kExpLinkCtlSta)
          return (regs[key(win, off)] & kExpLinkCtlMask) | kExpLinkStaLt | kExpLinkStaSlc;
        auto it = regs.find(key(win, off));
        return it == regs.end() ? 0u : it->second;
      }
      void writeHook(unsigned win, uint32_t off, uint32_t v)
      {
        writes.push_back({win, off});
        if (win == kWinDbi && off == 0x70 + kExpLinkCtlSta && (v & kExpLinkCtlRl)) triggered = true;
        regs[key(win, off)] = (regs[key(win, off)] & ~kExpLinkCtlMask) | (v & kExpLinkCtlMask);
      }
    } sm;
    sm.set(kWinDbi, 0x70, pcieCapHeader(2));
    sm.set(kWinDbi, 0x70 + kExpDevCap, 0x00000e00u);
    sm.set(kWinDbi, 0x70 + kExpLinkCap, 0x00524c23u);
    sm.set(kWinDbi, 0x70 + kExpLinkCtlSta, kExpLinkStaDllla | kExpLinkStaSlc);
    sm.set(kWinDbi, 0x70 + kExpDevCap2, kExpDevCap2Ltr);
    sm.set(kWinCfg, 0x70, pcieCapHeader(2));
    sm.set(kWinCfg, 0x70 + kExpDevCap, 0x00000e00u);
    sm.set(kWinCfg, 0x70 + kExpLinkCap, 0x00424c23u);
    sm.set(kWinCfg, 0x70 + kExpLinkCtlSta, kExpLinkStaSlc);
    sm.set(kWinCfg, 0x70 + kExpDevCap2, kExpDevCap2Ltr);

    Hw hw;
    hw.ctx = &sm;
    hw.read = [](void *p, unsigned w, uint32_t o) { return static_cast<StuckModel *>(p)->readHook(w, o); };
    hw.write = [](void *p, unsigned w, uint32_t o, uint32_t v, const char *) {
      static_cast<StuckModel *>(p)->writeHook(w, o, v);
    };
    hw.msleep = [](void *, unsigned) {};

    LinkState link;
    link.expCap = 0x70;
    link.endpointCap = 0x70;
    PciePmState caps;
    pciePmProbe(hw, link, caps);
    PciePmConfig cfg;
    pciePmConfigureBoot(hw, caps, cfg);
    CHECK(cfg.retrainFailed && !cfg.ccc && !cfg.ltr);
    CHECK(!(sm.regs[RegModel::key(kWinCfg, 0x70 + kExpLinkCtlSta)] & kExpLinkCtlCcc));
    CHECK(!(sm.regs[RegModel::key(kWinDbi, 0x70 + kExpLinkCtlSta)] & kExpLinkCtlCcc));
    CHECK(!(sm.regs[RegModel::key(kWinDbi, 0x70 + kExpDevCtl2)] & kExpDevCtl2LtrEn));
    CHECK(!(sm.regs[RegModel::key(kWinCfg, 0x70 + kExpDevCtl2)] & kExpDevCtl2LtrEn));

    sm.writes.clear();
    pciePmEnableL1(hw, caps, cfg, true);
    CHECK(!cfg.l1 && sm.writes.empty());
  }

  // (c) DLLLA==0 after retrain (when RP advertises DLLLARC) fails retrain and rolls back CCC.
  {
    struct DropModel : RegModel {
      bool triggered = false;
      uint32_t readHook(unsigned win, uint32_t off)
      {
        reads.push_back({win, off});
        if (triggered && win == kWinDbi && off == 0x70 + kExpLinkCtlSta)
          return (regs[key(win, off)] & kExpLinkCtlMask) | kExpLinkStaSlc;   // LT=0, DLLLA=0
        auto it = regs.find(key(win, off));
        return it == regs.end() ? 0u : it->second;
      }
      void writeHook(unsigned win, uint32_t off, uint32_t v)
      {
        writes.push_back({win, off});
        if (win == kWinDbi && off == 0x70 + kExpLinkCtlSta && (v & kExpLinkCtlRl)) triggered = true;
        regs[key(win, off)] = (regs[key(win, off)] & ~kExpLinkCtlMask) | (v & kExpLinkCtlMask);
      }
    } dm;
    dm.set(kWinDbi, 0x70, pcieCapHeader(2));
    dm.set(kWinDbi, 0x70 + kExpDevCap, 0x00000e00u);
    dm.set(kWinDbi, 0x70 + kExpLinkCap, 0x00524c23u);
    dm.set(kWinDbi, 0x70 + kExpLinkCtlSta, kExpLinkStaDllla | kExpLinkStaSlc);
    dm.set(kWinCfg, 0x70, pcieCapHeader(2));
    dm.set(kWinCfg, 0x70 + kExpDevCap, 0x00000e00u);
    dm.set(kWinCfg, 0x70 + kExpLinkCap, 0x00424c23u);
    dm.set(kWinCfg, 0x70 + kExpLinkCtlSta, kExpLinkStaSlc);

    Hw hw;
    hw.ctx = &dm;
    hw.read = [](void *p, unsigned w, uint32_t o) { return static_cast<DropModel *>(p)->readHook(w, o); };
    hw.write = [](void *p, unsigned w, uint32_t o, uint32_t v, const char *) {
      static_cast<DropModel *>(p)->writeHook(w, o, v);
    };
    hw.msleep = [](void *, unsigned) {};

    LinkState link;
    link.expCap = 0x70;
    link.endpointCap = 0x70;
    PciePmState caps;
    pciePmProbe(hw, link, caps);
    PciePmConfig cfg;
    pciePmConfigureBoot(hw, caps, cfg);
    CHECK(cfg.retrainFailed && !cfg.ccc);
    CHECK(!(dm.regs[RegModel::key(kWinCfg, 0x70 + kExpLinkCtlSta)] & kExpLinkCtlCcc));
    CHECK(!(dm.regs[RegModel::key(kWinDbi, 0x70 + kExpLinkCtlSta)] & kExpLinkCtlCcc));
  }
}

static void testEnableL1GatingOrderAndReadback()
{
  auto makeCaps = [](uint32_t rpLcap, uint32_t epLcap, uint32_t epDcap, RegModel &m, PciePmState &caps) {
    m.set(kWinDbi, 0x70, pcieCapHeader(2));
    m.set(kWinDbi, 0x70 + kExpDevCap, 0x00000e00u);
    m.set(kWinDbi, 0x70 + kExpLinkCap, rpLcap);
    m.set(kWinDbi, 0x70 + kExpLinkCtlSta, 0x30220040u);
    m.set(kWinCfg, 0x70, pcieCapHeader(2));
    m.set(kWinCfg, 0x70 + kExpDevCap, epDcap);
    m.set(kWinCfg, 0x70 + kExpLinkCap, epLcap);
    m.set(kWinCfg, 0x70 + kExpLinkCtlSta, 0x10220040u);
    LinkState link;
    link.expCap = 0x70;
    link.endpointCap = 0x70;
    pciePmProbe(m.hw(), link, caps);
    m.reads.clear();
    m.writes.clear();
  };

  // (a) multiVector=false blocks ASPM L1 with zero writes.
  {
    RegModel m;
    PciePmState caps;
    makeCaps(0x00524c23u, 0x00424c23u, 0x00000e00u, m, caps);
    PciePmConfig cfg;
    pciePmEnableL1(m.hw(), caps, cfg, false);
    CHECK(!cfg.l1 && !cfg.clkPm && m.writes.empty());
  }
  // (b) Latency check failure blocks ASPM L1 with zero writes.
  {
    RegModel m;
    PciePmState caps;
    // RP exit encoding 5 (32 us) > EP acceptable encoding 4 (16 us).
    makeCaps(kExpLinkCapAspmL1 | (5u << kExpLinkCapL1ElShift), kExpLinkCapAspmL1, 4u << kExpDevCapL1Shift, m, caps);
    PciePmConfig cfg;
    pciePmEnableL1(m.hw(), caps, cfg, true);
    CHECK(!cfg.l1LatencyOk && !cfg.l1 && m.writes.empty());
  }
  // (c) Happy path with CLKPM=0 (WCN7860): RC->EP order, L1 on, CLKREQ_EN untouched.
  {
    RegModel m;
    PciePmState caps;
    makeCaps(0x00524c23u, 0x00424c23u, 0x00000e00u, m, caps);
    PciePmConfig cfg;
    pciePmEnableL1(m.hw(), caps, cfg, true);
    CHECK(cfg.l1LatencyOk && cfg.l1 && !cfg.clkPm);
    CHECK(m.writes.size() == 2);
    if (m.writes.size() == 2) {
      CHECK(m.writes[0].win == kWinDbi && m.writes[1].win == kWinCfg);
    }
    CHECK((m.regs[RegModel::key(kWinDbi, 0x70 + kExpLinkCtlSta)] & kExpLinkCtlAspmMask) == kExpLinkCtlAspmL1);
    CHECK((m.regs[RegModel::key(kWinCfg, 0x70 + kExpLinkCtlSta)] & kExpLinkCtlAspmMask) == kExpLinkCtlAspmL1);
    CHECK(!(m.regs[RegModel::key(kWinCfg, 0x70 + kExpLinkCtlSta)] & kExpLinkCtlClkReqEn));
  }
  // (d) Happy path with CLKPM=1: CLKREQ_EN enabled on EP.
  {
    RegModel m;
    PciePmState caps;
    makeCaps(0x00524c23u, 0x00424c23u | kExpLinkCapClkPm, 0x00000e00u, m, caps);
    PciePmConfig cfg;
    pciePmEnableL1(m.hw(), caps, cfg, true);
    CHECK(cfg.l1LatencyOk && cfg.l1 && cfg.clkPm);
    CHECK(m.writes.size() == 3);
    CHECK((m.regs[RegModel::key(kWinCfg, 0x70 + kExpLinkCtlSta)] & kExpLinkCtlClkReqEn) != 0);
  }
  // (e) Readback mismatch rolls back via pciePmDisableAspm and leaves cfg.l1=false.
  {
    struct RejectModel : RegModel {
      void writeHook(unsigned win, uint32_t off, uint32_t v)
      {
        writes.push_back({win, off});
        if (win == kWinCfg && off == 0x70 + kExpLinkCtlSta && (v & kExpLinkCtlAspmL1))
          return;   // simulate EP ignoring L1 enable
        regs[key(win, off)] = v;
      }
    } rm;
    PciePmState caps;
    makeCaps(0x00524c23u, 0x00424c23u, 0x00000e00u, rm, caps);
    Hw hw = rm.hw();
    hw.ctx = &rm;
    hw.write = [](void *p, unsigned w, uint32_t o, uint32_t v, const char *) {
      static_cast<RejectModel *>(p)->writeHook(w, o, v);
    };
    PciePmConfig cfg;
    pciePmEnableL1(hw, caps, cfg, true);
    CHECK(!cfg.l1 && !cfg.clkPm);
    CHECK((rm.regs[RegModel::key(kWinDbi, 0x70 + kExpLinkCtlSta)] & kExpLinkCtlAspmMask) == 0u);
    CHECK((rm.regs[RegModel::key(kWinCfg, 0x70 + kExpLinkCtlSta)] & kExpLinkCtlAspmMask) == 0u);
  }
}

struct MhiModel {
  uint32_t chdb = 0x400u;
  uint32_t status = uint32_t(kStateM0) << kMhiStateShift;
  uint32_t ctrl = uint32_t(kStateM0) << kMhiStateShift;
  uint64_t now = 0;
  bool linkDown = false;
  std::vector<std::pair<uint32_t, uint32_t>> writes;
  std::vector<uint32_t> wakeWrites;
  std::vector<uint32_t> stateWrites;
  MhiIo io()
  {
    MhiIo h;
    h.ctx = this;
    h.read = [](void *p, uint32_t off) -> uint32_t {
      MhiModel &m = *static_cast<MhiModel *>(p);
      if (off == kMhiChdbOff) return m.chdb;
      if (off == kMhiStatus) return m.status;
      if (off == kMhiCtrl) return m.ctrl;
      return 0u;
    };
    h.write = [](void *p, uint32_t off, uint32_t val) {
      MhiModel &m = *static_cast<MhiModel *>(p);
      m.writes.push_back({off, val});
      if (off == kMhiCtrl) {
        m.ctrl = val;
        m.stateWrites.push_back((val >> kMhiStateShift) & 0xffu);
      } else if (off == m.chdb + 8u * kMhiDevWakeChannel) {
        m.wakeWrites.push_back(val);
      }
    };
    return h;
  }
};

static void testMhiPmInitBounds()
{
  MhiModel m;
  MhiPm pm;
  // Valid CHDBOFF = 0x400 -> wake DB at 0x7f8..0x7ff (< 0xfe0).
  CHECK(mhiPmInit(pm, m.io(), 0x1000u, true));
  CHECK(pm.chdbOff == 0x400u && pm.state == kMhiPmM0 && pm.wakeSet && pm.wakeRefs == 1u && !pm.enabled);
  // Reject < 0x100, unaligned, > reglen, and >= kAccessAlwaysOff (0xfe0).
  m.chdb = 0xfcu;
  CHECK(!mhiPmInit(pm, m.io(), 0x2000u, true));
  m.chdb = 0x402u;
  CHECK(!mhiPmInit(pm, m.io(), 0x2000u, true));
  m.chdb = 0x400u;
  CHECK(!mhiPmInit(pm, m.io(), 0x7fcu, true));
  m.chdb = 0xbf0u;   // 0xbf0 + 0x400 = 0xff0 > 0xfe0
  CHECK(!mhiPmInit(pm, m.io(), 0x2000u, true));
  m.chdb = 0xbe8u;   // 0xbe8 + 0x400 = 0xfe8 > 0xfe0
  CHECK(!mhiPmInit(pm, m.io(), 0x2000u, true));
  m.chdb = 0xbe0u;   // 0xbe0 + 0x400 = 0xfe0 == kAccessAlwaysOff (exact boundary accepted)
  CHECK(mhiPmInit(pm, m.io(), 0x2000u, false));
  CHECK(!pm.wakeSet && pm.wakeRefs == 0u);
}

static void testMhiPmIdleM1ToM2StayAsleep()
{
  MhiModel m;
  MhiPm pm;
  CHECK(mhiPmInit(pm, m.io(), 0x2000u, true));
  CHECK(mhiPmEnable(pm, m.io()));
  CHECK(pm.enabled && !pm.wakeSet && pm.wakeRefs == 0u);
  CHECK(m.wakeWrites.size() == 1 && m.wakeWrites[0] == 0u);

  mhiPmOnM1(pm, m.io(), false);
  CHECK(pm.state == kMhiPmM2 && pm.m1Events == 1u && pm.m2Entries == 1u && !pm.wakeSet);
  CHECK(pm.wakeAsserts == 0u && pm.wakeReleases == 1u);
  CHECK(m.stateWrites.size() == 1 && m.stateWrites[0] == kStateM2);
  CHECK(m.wakeWrites.size() == 1);   // stayed asleep with zero wake asserts
}

static void testMhiPmPendingWorkAndRefcountExitM2()
{
  // (a) hasPendingWork=true with wakeRefs=0 asserts wake with override=true; M0 drops wake back to 0.
  {
    MhiModel m;
    MhiPm pm;
    CHECK(mhiPmInit(pm, m.io(), 0x2000u, true));
    CHECK(mhiPmEnable(pm, m.io()));
    m.wakeWrites.clear();
    mhiPmOnM1(pm, m.io(), true);
    CHECK(pm.state == kMhiPmM2 && pm.wakeSet && pm.wakeRefs == 0u);
    CHECK(m.wakeWrites.size() == 1 && m.wakeWrites[0] == 1u);
    unsigned ringed = 0;
    mhiPmOnM0(pm, m.io(), [&] { ++ringed; });
    CHECK(ringed == 1u && pm.state == kMhiPmM0 && !pm.wakeSet && pm.wakeRefs == 0u);
    CHECK(m.wakeWrites.size() == 2 && m.wakeWrites[1] == 0u);
  }
  // (b) wakeRefs > 0 toggles wake 0->1 if already set, and M0 keeps wake=1 held.
  {
    MhiModel m;
    MhiPm pm;
    CHECK(mhiPmInit(pm, m.io(), 0x2000u, true));
    CHECK(mhiPmEnable(pm, m.io()));
    mhiPmWakeGet(pm, m.io(), true);
    m.wakeWrites.clear();
    mhiPmOnM1(pm, m.io(), false);
    CHECK(pm.state == kMhiPmM2 && pm.wakeSet && pm.wakeRefs == 1u);
    CHECK(m.wakeWrites.size() == 2 && m.wakeWrites[0] == 0u && m.wakeWrites[1] == 1u);
    unsigned ringed = 0;
    mhiPmOnM0(pm, m.io(), [&] { ++ringed; });
    CHECK(ringed == 1u && pm.state == kMhiPmM0 && pm.wakeSet && pm.wakeRefs == 1u);
    CHECK(m.wakeWrites.size() == 2);   // wake stayed asserted
    mhiPmWakePut(pm, m.io(), false);
    CHECK(!pm.wakeSet && pm.wakeRefs == 0u && m.wakeWrites.size() == 3 && m.wakeWrites[2] == 0u);
  }
}

static void testMhiPmWakeSyncFromM2()
{
  MhiModel m;
  MhiPm pm;
  CHECK(mhiPmInit(pm, m.io(), 0x2000u, true));
  CHECK(mhiPmEnable(pm, m.io()));
  mhiPmOnM1(pm, m.io(), false);
  m.status = uint32_t(kStateM2) << kMhiStateShift;
  m.wakeWrites.clear();

  unsigned drains = 0;
  const bool ok = mhiPmWakeSync(
      pm, m.io(),
      [&] {
        ++drains;
        if (drains == 2) {
          m.status = uint32_t(kStateM0) << kMhiStateShift;
          mhiPmOnM0(pm, m.io(), [] {});
        }
      },
      [&](unsigned) { ++m.now; }, [&](unsigned ms) { m.now += ms; }, [&] { return m.now; },
      [&] { return m.linkDown; });
  CHECK(ok && pm.state == kMhiPmM0 && pm.wakeSet && pm.wakeRefs == 1u);
  CHECK(pm.wakeSyncWaits == 1u && pm.wakeTimeouts == 0u && drains == 2u);
  CHECK(m.wakeWrites.size() == 1 && m.wakeWrites[0] == 1u);
  mhiPmWakePut(pm, m.io(), false);
  CHECK(!pm.wakeSet && pm.wakeRefs == 0u && m.wakeWrites.size() == 2 && m.wakeWrites[1] == 0u);
}

static void testMhiPmWakeSyncPendingM1Race()
{
  MhiModel m;
  MhiPm pm;
  CHECK(mhiPmInit(pm, m.io(), 0x2000u, true));
  CHECK(mhiPmEnable(pm, m.io()));
  // Software thinks M0, hardware already moved to M1 and ER0 holds unprocessed M1.
  m.status = uint32_t(kStateM1) << kMhiStateShift;
  m.wakeWrites.clear();
  unsigned drains = 0;
  const bool ok = mhiPmWakeSync(
      pm, m.io(),
      [&] {
        ++drains;
        if (drains == 1) mhiPmOnM1(pm, m.io(), false);
        else if (drains == 3) {
          m.status = uint32_t(kStateM0) << kMhiStateShift;
          mhiPmOnM0(pm, m.io(), [] {});
        }
      },
      [&](unsigned) { ++m.now; }, [&](unsigned ms) { m.now += ms; }, [&] { return m.now; },
      [&] { return m.linkDown; });
  CHECK(ok && pm.state == kMhiPmM0 && pm.wakeSet && pm.wakeRefs == 1u);
  CHECK(pm.m1Events == 1u && pm.m2Entries == 1u && pm.m0Events == 1u && pm.wakeTimeouts == 0u);
}

static void testMhiPmWakeSyncAbortPaths()
{
  // (a) link-down before start
  {
    MhiModel m;
    MhiPm pm;
    CHECK(mhiPmInit(pm, m.io(), 0x2000u, true));
    CHECK(mhiPmEnable(pm, m.io()));
    m.linkDown = true;
    CHECK(!mhiPmWakeSync(pm, m.io(), [] {}, [](unsigned) {}, [](unsigned) {}, [&] { return m.now; },
                         [&] { return m.linkDown; }));
    CHECK(pm.wakeRefs == 0u);
  }
  // (b) MHISTATUS = 0xffffffff
  {
    MhiModel m;
    MhiPm pm;
    CHECK(mhiPmInit(pm, m.io(), 0x2000u, true));
    CHECK(mhiPmEnable(pm, m.io()));
    m.status = 0xffffffffu;
    CHECK(!mhiPmWakeSync(pm, m.io(), [] {}, [](unsigned) {}, [](unsigned) {}, [&] { return m.now; },
                         [&] { return m.linkDown; }));
    CHECK(pm.state == kMhiPmError && !pm.enabled && pm.wakeRefs == 0u);
  }
  // (c) SYS_ERR
  {
    MhiModel m;
    MhiPm pm;
    CHECK(mhiPmInit(pm, m.io(), 0x2000u, true));
    CHECK(mhiPmEnable(pm, m.io()));
    m.status = kMhiStatusSysErr | (uint32_t(kStateSysErr) << kMhiStateShift);
    CHECK(!mhiPmWakeSync(pm, m.io(), [] {}, [](unsigned) {}, [](unsigned) {}, [&] { return m.now; },
                         [&] { return m.linkDown; }));
    CHECK(pm.state == kMhiPmError && !pm.enabled && pm.wakeRefs == 0u);
  }
  // (d) timeout
  {
    MhiModel m;
    MhiPm pm;
    CHECK(mhiPmInit(pm, m.io(), 0x2000u, true));
    CHECK(mhiPmEnable(pm, m.io()));
    mhiPmOnM1(pm, m.io(), false);
    m.status = uint32_t(kStateM2) << kMhiStateShift;
    CHECK(!mhiPmWakeSync(
        pm, m.io(), [] {}, [&](unsigned) { ++m.now; }, [&](unsigned ms) { m.now += ms; }, [&] { return m.now; },
        [&] { return m.linkDown; }, 5u));
    CHECK(pm.wakeTimeouts == 1u && pm.wakeRefs == 0u && !pm.wakeSet);
  }
}

static void testMhiPmDisable()
{
  // (a) Successful disable wakes from M2 to M0, holds wake=1, and sets enabled=false.
  {
    MhiModel m;
    MhiPm pm;
    CHECK(mhiPmInit(pm, m.io(), 0x2000u, true));
    CHECK(mhiPmEnable(pm, m.io()));
    mhiPmOnM1(pm, m.io(), false);
    m.status = uint32_t(kStateM2) << kMhiStateShift;
    const bool ok = mhiPmDisable(
        pm, m.io(),
        [&] {
          m.status = uint32_t(kStateM0) << kMhiStateShift;
          mhiPmOnM0(pm, m.io(), [] {});
        },
        [&](unsigned) { ++m.now; }, [&](unsigned ms) { m.now += ms; }, [&] { return m.now; },
        [&] { return m.linkDown; });
    CHECK(ok && !pm.enabled && pm.state == kMhiPmM0 && pm.wakeSet && pm.wakeRefs >= 1u);
  }
  // (b) Failed wake keeps pm.enabled=true (never fails open) and releases refcount (F1).
  {
    MhiModel m;
    MhiPm pm;
    CHECK(mhiPmInit(pm, m.io(), 0x2000u, true));
    CHECK(mhiPmEnable(pm, m.io()));
    mhiPmOnM1(pm, m.io(), false);
    m.status = uint32_t(kStateM2) << kMhiStateShift;
    const bool ok = mhiPmDisable(
        pm, m.io(), [] {}, [&](unsigned) { ++m.now; }, [&](unsigned ms) { m.now += ms; }, [&] { return m.now; },
        [&] { return m.linkDown; }, 5u);
    CHECK(!ok && pm.enabled && pm.state == kMhiPmM2 && pm.wakeRefs == 0u && pm.wakeTimeouts == 1u);
  }
  // (c) Balanced final release followed by mhiPmEnsureAwake re-establishes M0 (F2).
  {
    MhiModel m;
    MhiPm pm;
    CHECK(mhiPmInit(pm, m.io(), 0x2000u, true));
    CHECK(mhiPmEnable(pm, m.io()));
    CHECK(mhiPmDisable(
        pm, m.io(), [] {}, [&](unsigned) { ++m.now; }, [&](unsigned ms) { m.now += ms; }, [&] { return m.now; },
        [&] { return m.linkDown; }));
    CHECK(!pm.enabled && pm.wakeSet && pm.wakeRefs == 1u);
    mhiPmReleaseFinal(pm, m.io());
    CHECK(!pm.enabled && !pm.wakeSet && pm.wakeRefs == 0u);
    // Simulate device drifting to M2 while idle after final release; mhiPmEnsureAwake must wake it!
    m.status = uint32_t(kStateM2) << kMhiStateShift;
    unsigned drains = 0;
    const bool awake = mhiPmEnsureAwake(
        pm, m.io(),
        [&] {
          if (++drains == 2) {
            m.status = uint32_t(kStateM0) << kMhiStateShift;
            mhiPmOnM0(pm, m.io(), [] {});
          }
        },
        [&](unsigned) { ++m.now; }, [&](unsigned ms) { m.now += ms; }, [&] { return m.now; },
        [&] { return m.linkDown; });
    CHECK(awake && !pm.enabled && pm.state == kMhiPmM0 && pm.wakeSet && pm.wakeRefs == 1u);
  }
  // (d) mhiPmEnsureAwake on kMhiPmError returns false without touching device (F3).
  {
    MhiModel m;
    MhiPm pm;
    CHECK(mhiPmInit(pm, m.io(), 0x2000u, true));
    mhiPmOnError(pm);
    m.wakeWrites.clear();
    const bool awake = mhiPmEnsureAwake(
        pm, m.io(), [] {}, [&](unsigned) {}, [&](unsigned) {}, [&] { return m.now; },
        [&] { return m.linkDown; });
    CHECK(!awake && pm.state == kMhiPmError && m.wakeWrites.empty());
  }
}

static void testMhiPmShouldPollHealth()
{
  MhiPm pm;
  pm.enabled = false;
  pm.state = kMhiPmM2;
  // Disabled PM always polls.
  CHECK(mhiPmShouldPollHealth(pm, true, false, 1000, 999));
  // Unhealthy IRQ always polls.
  pm.enabled = true;
  CHECK(mhiPmShouldPollHealth(pm, false, false, 1000, 999));
  // Seeing MHI/ER0 events always polls even in M2 or within the watchdog interval.
  CHECK(mhiPmShouldPollHealth(pm, true, true, 1000, 999));
  // Idle in M2 with healthy IRQs skips polling even after the interval expires.
  CHECK(!mhiPmShouldPollHealth(pm, true, false, 20000, 1000));
  // In M0, skip polling before the interval expires or if the clock moves backwards.
  pm.state = kMhiPmM0;
  CHECK(!mhiPmShouldPollHealth(pm, true, false, 10999, 1000));
  CHECK(!mhiPmShouldPollHealth(pm, true, false, 500, 1000));
  // In M0, poll when never sampled or once the watchdog interval has elapsed.
  CHECK(mhiPmShouldPollHealth(pm, true, false, 1000, 0));
  CHECK(mhiPmShouldPollHealth(pm, true, false, 11000, 1000));
}

}  // namespace

int main()
{
  testProbeAndLiveSample();
  testPcieCapVersion1SkipsDev2();
  testCountersZeroHazardWindows();
  testRootPortDbiBoundary();
  testMalformedExtCapLists();
  testMissingCapabilitiesClearReusedState();
  testOutboundBlockerInit();
  testOutboundBlockerEnable();
  testFlushClear();
  testDevCapProbedAndPoisonRejected();
  testL1LatencyCheck();
  testConfigureBootCommonClockAndLtr();
  testEnableL1GatingOrderAndReadback();
  testMhiPmInitBounds();
  testMhiPmIdleM1ToM2StayAsleep();
  testMhiPmPendingWorkAndRefcountExitM2();
  testMhiPmWakeSyncFromM2();
  testMhiPmWakeSyncPendingM1Race();
  testMhiPmWakeSyncAbortPaths();
  testMhiPmDisable();
  testMhiPmShouldPollHealth();
  if (failures) {
    std::printf("pcie_pm_host: %d failures\n", failures);
    return 1;
  }
  std::printf("pcie_pm_host: all passed\n");
  return 0;
}
