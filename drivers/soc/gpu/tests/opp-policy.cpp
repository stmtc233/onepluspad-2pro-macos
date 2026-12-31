// SPDX-License-Identifier: BSD-2-Clause-Patent
// Uses the pinned upstream A830PowerFakes.h register/scheduler model.
#include "GpuDesk.h"
#include "ErhaiGpuInputs.h"
#include "A830Suspend.h"
#include "Adreno830OppMax.h"
#include "../../thermal/ThermalEnvelope.h"

static const Adreno830Level bins[][16] = {SM8750_GPU_BIN0_LEVELS, SM8750_GPU_BIN1_LEVELS,
    SM8750_GPU_BIN2_LEVELS, SM8750_GPU_BIN3_LEVELS, SM8750_GPU_BIN4_LEVELS, SM8750_GPU_BIN5_LEVELS};
static const unsigned counts[] = {SM8750_GPU_BIN0_COUNT, SM8750_GPU_BIN1_COUNT, SM8750_GPU_BIN2_COUNT,
    SM8750_GPU_BIN3_COUNT, SM8750_GPU_BIN4_COUNT, SM8750_GPU_BIN5_COUNT};
static uint32_t temperature = 450;
static uint32_t tsens(void *, uint32_t) { return temperature | (1u << 21); }

static void initBin2(A830PowerState &power, A830Recovery &recovery, A830Dcvs &dcvs, A830DcvsConfig c)
{
    resetAll();
    CHECK(power.init(A830PowerConfig{},gIo,gPowerEnv,gPowerOps)==kIOReturnSuccess);
    CHECK(recovery.init(A830RecoveryConfig{},gIo,gPowerEnv,gPowerOps,gRecoveryOps,&power)==kIOReturnSuccess);
    power.start(c.initialLevel,c.initialBus);
    static const A830DcvsTable table={bins[2],uint8_t(counts[2]),kDdr,12};
    static const Sm8750TsensIo sensors={nullptr,tsens};
    temperature=450;
    CHECK(dcvs.init(c,table,gIo,gPowerEnv,gDcvsOps,&power,&recovery,&sensors)==kIOReturnSuccess);
    CHECK(dcvs.start()==kIOReturnSuccess);
}

/* The desk under the governor, on erhai's levels. */
struct GovernedDesk {
    A830PowerState power;A830Recovery recovery;A830Dcvs dcvs;
    Desk desk{dcvs};
    GovernedDesk()
    {
        A830DcvsConfig c;
        c.acd=true;c.initialLevel=1;c.idleWindowMs=250;
        initBin2(power,recovery,dcvs,c);
    }
    Desk &settled(const Desk::Load &load) {desk.run(&load,1000);desk.count();desk.run(&load,5000);return desk;}
};

static void testDisplayedFrames()
{
    {   // A light repaint every refresh, begun late in it: still being drawn shortly before each refresh, and in time at a low clock.
        GovernedDesk g;
        const Desk &d=g.settled({.kcycles=700,.startMs=4.5,.ahead=1});
        CHECK(d.fps()>119 && d.mhz()<350);
    }
    {   // 330 MHz of work.
        GovernedDesk g;
        const Desk &d=g.settled({.kcycles=2750,.startMs=4.5});
        CHECK(d.fps()>119 && d.mhz()<530 && d.high()==0);
    }
    {   // Frames of 9.5 ms at 443 MHz: 60 Hz would keep the GPU 57 % busy; it goes up until they make every refresh.
        GovernedDesk g;
        const Desk &d=g.settled({.kcycles=4200,.ahead=1});
        CHECK(d.fps()>119 && d.high()==0);
    }
    {   // Frames no clock makes faster: the clock is not raised for them but for a try a second.
        GovernedDesk g;
        const Desk &d=g.settled({.kcycles=1500,.fixedMs=7.5,.ahead=1});
        CHECK(d.fps()<61 && d.high()<0.2);
    }
    {   // Frames the top clock does not make in time: what 60 Hz needs is enough.
        GovernedDesk g;
        const Desk &d=g.settled({.kcycles=9500,.ahead=1});
        CHECK(d.fps()>59 && d.fps()<61 && d.mhz()<840);
    }
    {   // A video on the 120 Hz panel, drawn late in the refresh: no clock shows more of it.
        for(const double start:{0.5,2.5,4.5,6.5}) {
            GovernedDesk g;
            const Desk &d=g.settled({.kcycles=3700,.startMs=start,.everyRefresh=2,.ahead=2});
            CHECK(d.fps()>59 && d.fps()<61 && d.mhz()<620 && d.high()==0);
        }
    }
    {   // A video with a frame of the interface between two of its own, about three times a second.
        GovernedDesk g;
        const Desk::Load video={.kcycles=4100,.startMs=2.5,.everyRefresh=2},both={.kcycles=4100,.startMs=2.5};
        const auto seconds=[&](unsigned n) {for(n*=3;n;--n)g.desk.run(&video,325),g.desk.run(&both,Desk::Refresh/1e6);};
        seconds(1);
        g.desk.count();
        seconds(5);
        CHECK(g.desk.fps()>59 && g.desk.mhz()<700 && g.desk.high()<0.15);
    }
    {   // From a video to an animation: every refresh again at once.
        GovernedDesk g;
        const Desk::Load video={.kcycles=3700,.startMs=4.5,.everyRefresh=2},drag={.kcycles=2700};
        g.settled(video);
        g.desk.count();
        g.desk.run(&drag,250);
        CHECK(g.desk.fps()>112);
    }
    {   // Begun too late for the next refresh, they still make the one after it.
        GovernedDesk g;
        const Desk &d=g.settled({.kcycles=4200,.startMs=4.5,.ahead=1});
        CHECK(d.fps()>59 && d.high()==0);
    }
    {   // An animation begun on a quiet desktop, one frame at a time: a frame that misses its refresh does not make it a video.
        GovernedDesk g;
        const Desk &d=g.settled({.kcycles=2700,.startMs=4.5,.ahead=1});
        CHECK(d.fps()>119);
    }
    {   // One heavy frame among light ones: forgotten after some windows, and the light ones never double on it.
        GovernedDesk g;
        const Desk::Load light={.kcycles=700},heavy={.kcycles=6000};
        g.settled(light);
        const uint8_t before=g.dcvs.level();
        g.desk.run(&heavy,8);
        uint8_t most=0;
        for(unsigned i=0;i<15;++i) {g.desk.run(&light,10);if(g.dcvs.level()>most)most=g.dcvs.level();}
        CHECK(most>before && g.dcvs.level()==before);
    }
}

static void testWaitedWork()
{
    // A third of a millisecond at the top clock, waited for by a CPU that then needs one for the next piece; nothing was shown yet, or a caret.
    const Desk::Load caret={.kcycles=300,.everyRefresh=60};
    for(const bool shown:{false,true}) {
        GovernedDesk g;
        if(shown)g.settled(caret);
        g.desk.waited(330,1,500);
        g.desk.count();
        const double rate=g.desk.waited(330,1,3000);
        CHECK(rate>550 && g.desk.mhz()<600);
    }
    // The same share of the time with frames of a display whose deadlines the clock does not follow, 15 a second.
    A830Governor governor;
    uint64_t now=1000000000;
    const auto windows=[&](bool shown) {
        for(unsigned i=0;i<24;++i,now+=16666667) {if(shown && i%4==0)governor.shown(now);governor.window(now,400000,450);}
        return governor.khz();
    };
    CHECK(windows(true)==240000);
    CHECK(windows(false)==400000);
    CHECK(windows(true)==240000);
}

static void testIdleAndResume()
{
    GovernedDesk g;
    const Desk::Load video={.kcycles=5000,.everyRefresh=2};
    g.settled(video);
    const uint32_t running=g.dcvs.khz(g.dcvs.level());
    CHECK(running>=443000);
    g.desk.run(nullptr,130);
    CHECK(g.dcvs.isIdle() && g.dcvs.level()==1);
    // Nothing looks at an idle GPU for idleWindowMs; the first submission does, and starts at twice what the load needed before.
    const uint32_t votes=g.dcvs.stats().votes;
    g.desk.run(nullptr,400);
    CHECK(g.dcvs.stats().votes==votes);
    g.desk.run(&video,17);
    CHECK(!g.dcvs.isIdle() && g.dcvs.khz(g.dcvs.level())>running);
    g.desk.run(&video,600);
    CHECK(g.dcvs.khz(g.dcvs.level())==running);
    // A light one does not inherit it: the resume is from what was asked last, for the one window that measures it.
    const Desk::Load caret={.kcycles=300,.everyRefresh=60};
    g.desk.run(&caret,2000);
    g.desk.count();
    g.desk.run(&caret,2000);
    CHECK(g.desk.mhz()<200);
    // The first frame of an animation is a whole desktop's: 4 million cycles make its refresh.
    g.desk.run(nullptr,200);
    CHECK(g.dcvs.isIdle());
    g.desk.run(&video,5);
    CHECK(g.dcvs.khz(g.dcvs.level())>=700000);
}

/* A submission between the look that finds the GPU idle and the mark of it. */
static void testIdleRace()
{
    GovernedDesk g;
    g.dcvs.noteSubmit();
    g.desk.run(nullptr,60);
    gHw.readHook=[&](uint8_t window,uint32_t offset,uint32_t *) {
        if(window==A830PowerWinGmu && offset==M(A8XX_GMUCX_POWER_COUNTER_XOCLK_H_0) && gEnv.wakes==0) {
            const uint64_t now=gEnv.now;
            gEnv.now-=65000000;g.dcvs.noteSubmit();gEnv.now=now;   // its time is not stored yet
            gHw.readHook=nullptr;
        }
        return false;
    };
    gEnv.now+=20000000;
    CHECK(g.dcvs.serviceTick(gEnv.now)<=gEnv.now+1000000 && g.dcvs.isIdle());
    gEnv.now+=1000000;
    g.dcvs.serviceTick(gEnv.now);
    CHECK(!g.dcvs.isIdle());
}

static void testThermalVoteRounding()
{
    A830PowerState power;
    A830Recovery recovery;
    A830Dcvs dcvs;
    A830DcvsConfig config;
    config.acd=true;
    initBin2(power,recovery,dcvs,config);
    sm8750thermal::envelope::GpuVote slot;
    unsigned attempts=0;
    bool online=true;
    auto vote=[&](unsigned khz) {
        ++attempts;
        if(online)adreno830_dcvs_set_ceiling(khz);
        return online;
    };
    auto update=[&](unsigned khz,unsigned required) {
        slot.update(khz,required,vote,adreno830_dcvs_park_if_above);
        dcvs.serviceTick(gEnv.now);
        return dcvs.khz(dcvs.ceiling());
    };

    CHECK(update(825000,0)==734000);
    online=false;
    CHECK(update(734000,734000)==734000);
    CHECK(update(734000,734000)==734000 && attempts==3);
    online=true;
    CHECK(update(734000,734000)==734000 && attempts==4);
    CHECK(update(0,0)==1100000);  // A permanent park would prevent this release.
    online=false;
    adreno830_dcvs_set_ceiling(525000);  // Another client holds a tighter slot.
    CHECK(update(734000,734000)==525000);
    adreno830_dcvs_set_ceiling(0);
    CHECK(update(734000,734000)==160000);  // An unprotected 1100 MHz bin still parks.
}

static void testOppMaxPublication()
{
    for (unsigned bin = 0; bin < 6; ++bin) {
        Adreno830OppMax published;
        A830VoteTables votes{};
        CHECK(published.mhz() == 0);
        for (unsigned i = 0; i < counts[bin]; ++i) {
            votes.level[i] = bins[bin][i];
            ++votes.levels;
            CHECK(published.mhz() == 0);
        }
        published.publish(votes);
        CHECK(published.mhz() == bins[bin][counts[bin] - 1].khz / 1000);
    }
}

/* The DCVS on erhai's fused bin 2 under a saturating load: the whole table (1100 MHz) with ACD, the fastest level without an ACD value
 * (342 MHz) without it, said so in ceilingWhy; the sensors decide nothing here (105 C reported, the ceiling unchanged): only the external
 * ceiling, the thermal control's, lowers it. */
static void testFullTableAndAcd()
{
    for (unsigned bin=0; bin<6; ++bin) {
        resetAll();
        A830PowerState power;
        A830Recovery recovery;
        A830Dcvs dcvs;
        CHECK(power.init(A830PowerConfig{},gIo,gPowerEnv,gPowerOps)==kIOReturnSuccess);
        CHECK(recovery.init(A830RecoveryConfig{},gIo,gPowerEnv,gPowerOps,gRecoveryOps,&power)==kIOReturnSuccess);
        power.start(1,2);
        A830DcvsConfig c;
        c.acd=true;c.initialLevel=1;c.initialBus=2;
        const A830DcvsTable table={bins[bin],uint8_t(counts[bin]),kDdr,12};
        const Sm8750TsensIo sensors={nullptr,tsens};
        temperature=450;
        CHECK(dcvs.init(c,table,gIo,gPowerEnv,gDcvsOps,&power,&recovery,&sensors)==kIOReturnSuccess);
        CHECK(dcvs.start()==kIOReturnSuccess);
        const auto step=[&] {
            gEnv.now+=16000000;
            gHw.busyTicks+=uint64_t(A830_XO_HZ)*16/1000;
            dcvs.noteSubmit();++gOps.lastSubmitted;gOps.retired=gOps.lastSubmitted;
            dcvs.serviceTick(gEnv.now);
        };
        for(unsigned i=0;i<20;++i)step();
        CHECK(dcvs.khz(dcvs.ceiling())==bins[bin][counts[bin]-1].khz && dcvs.stats().ceilingWhy==0);
        CHECK(dcvs.khz(dcvs.level())==bins[bin][counts[bin]-1].khz);
        if(bin==2)CHECK(dcvs.khz(dcvs.ceiling())==1100000);
        dcvs.setAcd(false);
        CHECK(dcvs.khz(dcvs.ceiling())==342000 && dcvs.stats().ceilingWhy==A830DcvsCeilingAcdOff);
        dcvs.setAcd(true);
        for(unsigned i=0;i<4;++i)step();
        temperature=1100;step();step();
        CHECK(dcvs.stats().tempDeci==1100 && dcvs.stats().zone==Sm8750ThermalCritical && !dcvs.stats().limiting);
        CHECK(dcvs.ceiling()==counts[bin] && dcvs.khz(dcvs.level())==bins[bin][counts[bin]-1].khz);
        adreno830_dcvs_set_ceiling(342000);step();
        CHECK(dcvs.khz(dcvs.ceiling())==342000 && dcvs.khz(dcvs.level())==342000);
        CHECK(dcvs.stats().tempDeci==1100 && dcvs.stats().limiting);
        adreno830_dcvs_set_ceiling(0);step();
        CHECK(dcvs.ceiling()==counts[bin]);
        temperature=450;
    }
}

/* A vote the GMU refuses keeps the level and goes again with the next window's decision (never ends the frequency changes); a vote
 * with no answer is a GMU failure for the recovery. */
static void testVoteFailures()
{
    resetAll();
    A830PowerState power;A830Recovery recovery;A830Dcvs dcvs;
    A830DcvsConfig c;
    c.acd=true;c.initialLevel=1;c.initialBus=2;
    initBin2(power,recovery,dcvs,c);
    const auto step=[&] {
        gEnv.now+=16000000;
        gHw.busyTicks+=uint64_t(A830_XO_HZ)*16/1000;
        dcvs.noteSubmit();++gOps.lastSubmitted;gOps.retired=gOps.lastSubmitted;
        dcvs.serviceTick(gEnv.now);
    };
    step();
    const uint8_t before=dcvs.level();
    gOps.fail["perfVote"]=kIOReturnIOError;
    step();
    CHECK(dcvs.stats().voteFailures==1 && dcvs.level()==before && !recovery.pending());
    const unsigned votes=gOps.count("perfVote");
    dcvs.serviceTick(gEnv.now);   /* the same decision: not sent again */
    CHECK(gOps.count("perfVote")==votes);
    for(unsigned i=0;i<20;++i)step();
    CHECK(dcvs.level()==14 && dcvs.stats().voteFailures==1);
    dcvs.setAcd(false);step();
    gOps.fail["perfVote"]=kIOReturnNotResponding;
    dcvs.setAcd(true);step();
    CHECK(dcvs.stats().voteTimeouts==1 && recovery.pending());
}

/* The system suspend: a failed entry leaves the next sleep free to take part. */
static void testSuspendFailures()
{
    A830SuspendMachine m;
    CHECK(m.sleepWanted());
    m.sleepDone(A830SuspendFailed);
    CHECK(A830SuspendMachine::cancelWanted(A830SuspendFailed) && m.sleepWanted() && m.refusals==1);
    m.sleepDone(A830SuspendOk);
    CHECK(!m.sleepWanted() && m.wakeWanted());
}

/* A failed P1 slumber entry goes to the recovery; once the GPU is back, the next quiet period slumbers again. */
static void testSlumberAfterFailure()
{
    resetAll();
    A830PowerState power;A830Recovery recovery;
    A830PowerConfig pc;
    pc.slumber=A830SlumberFull;pc.idleMs=50;
    CHECK(power.init(pc,gIo,gPowerEnv,gPowerOps)==kIOReturnSuccess);
    CHECK(recovery.init(A830RecoveryConfig{},gIo,gPowerEnv,gPowerOps,gRecoveryOps,&power)==kIOReturnSuccess);
    power.start(1,2);
    gOps.fail["rsccSleep"]=kIOReturnTimeout;
    power.tick(gEnv.now);
    gEnv.now+=100000000ull;
    power.tick(gEnv.now);
    CHECK(power.stats().failures==1 && recovery.pending());
    CHECK(recovery.runPending()==kIOReturnSuccess && power.phase()==A830PowerActive);
    const uint32_t entries=power.stats().entries;
    gEnv.now+=100000000ull;
    power.tick(gEnv.now);
    gEnv.now+=100000000ull;
    power.tick(gEnv.now);
    CHECK(power.stats().entries==entries+1 && power.phase()==A830PowerSlumber);
}

static void testRecoveryAccounting()
{
    constexpr uint64_t Ms=1000000ull;
    GovernedDesk g;
    const auto &ns=g.dcvs.stats().levelNs;
    gOps.during=[](const std::string &op) {if(op=="gmuStart")gEnv.now+=3*Ms;};

    // Failed slumber leaves the GPU down both before and during the restart.
    gOps.fail["rsccSleep"]=kIOReturnTimeout;
    CHECK(g.power.enterSlumber(A830SlumberFull)==kIOReturnTimeout);
    CHECK(g.power.phase()==A830PowerRecovering && g.recovery.pending());
    gEnv.now+=7*Ms;
    g.dcvs.serviceTick(gEnv.now);
    CHECK(g.power.phase()==A830PowerActive && ns[0]==10*Ms && ns[1]==0);

    // A reported HFI fault leaves the GPU active until recovery starts.
    const uint8_t level=g.dcvs.level();
    g.recovery.report(A830FaultHfi,0);
    gOps.fail["gmuStart"]=kIOReturnTimeout;
    gEnv.now+=5*Ms;
    g.dcvs.serviceTick(gEnv.now);
    CHECK(g.recovery.lost() && ns[level]==5*Ms && ns[0]==13*Ms);
    gEnv.now+=2*Ms;
    g.dcvs.serviceTick(gEnv.now);
    CHECK(ns[level]==5*Ms && ns[0]==15*Ms);
}

/* A submission wakes the GPU before the service thread looks again. */
static void testSubmitWakeAccounting()
{
    constexpr uint64_t Ms=1000000ull;
    GovernedDesk g;
    const auto &ns=g.dcvs.stats().levelNs;
    CHECK(g.power.enterSlumber(A830SlumberFull)==kIOReturnSuccess);
    g.dcvs.serviceTick(gEnv.now);
    const uint64_t slept=ns[0],ran=ns[1];
    gOps.during=[](const std::string &op) {if(op=="gmuStart")gEnv.now+=3*Ms;};
    gEnv.now+=50*Ms;
    CHECK(g.power.acquire()==kIOReturnSuccess);
    g.power.release();
    gEnv.now+=5*Ms;
    g.dcvs.serviceTick(gEnv.now);
    CHECK(ns[0]==slept+53*Ms && ns[1]==ran+5*Ms);
}

/* A wake request during a tick, after the tick ran: the wait that follows does not sleep through it. */
static void testWakeDuringTick()
{
    GovernedDesk g;
    g.dcvs.noteSubmit();
    g.desk.run(nullptr,60);
    const uint64_t next=g.dcvs.serviceTick(gEnv.now);
    CHECK(next>gEnv.now);
    g.dcvs.noteCeiling();
    const uint64_t then=gEnv.now;
    g.power.waitService(next);
    CHECK(gEnv.now==then);
    g.power.waitService(next);
    CHECK(gEnv.now==next);
}

static void testClosedLoopWakeAndCeilings()
{
    constexpr uint64_t Ms=1000000ull;
    resetAll();
    A830PowerState power;A830Recovery recovery;A830Dcvs dcvs;
    A830PowerConfig pc;
    pc.slumber=A830SlumberFull;pc.idleMs=500;
    CHECK(power.init(pc,gIo,gPowerEnv,gPowerOps)==kIOReturnSuccess);
    CHECK(recovery.init(A830RecoveryConfig{},gIo,gPowerEnv,gPowerOps,gRecoveryOps,&power)==kIOReturnSuccess);
    power.start(1,2);
    A830DcvsConfig c;
    c.acd=true;c.initialLevel=1;c.initialBus=2;
    c.idleWindowMs=250;
    static const A830DcvsTable table={bins[2],uint8_t(counts[2]),kDdr,12};
    static const Sm8750TsensIo sensors={nullptr,tsens};
    temperature=450;
    CHECK(dcvs.init(c,table,gIo,gPowerEnv,gDcvsOps,&power,&recovery,&sensors)==kIOReturnSuccess);
    CHECK(dcvs.start()==kIOReturnSuccess);
    dcvs.serviceTick(gEnv.now);
    CHECK(dcvs.level()==1 && dcvs.bus()==2 && power.phase()==A830PowerActive);

    // 1. Quiet past idleMs: active idle stays at 160 MHz / bus 2, enters slumber with exact 600 ms residency accounting, no short poll.
    const uint64_t activeBefore=dcvs.stats().levelNs[1];
    gEnv.now+=600*Ms;
    dcvs.serviceTick(gEnv.now);
    CHECK(power.phase()==A830PowerSlumber);
    CHECK(dcvs.stats().levelNs[1]==activeBefore+600*Ms && dcvs.stats().levelNs[0]==0);
    gEnv.now+=600*Ms;
    uint64_t next=dcvs.serviceTick(gEnv.now);
    CHECK(power.phase()==A830PowerSlumber && next>=gEnv.now+500*Ms);

    // 2. Real submission from slumber wakes atomically via A830WakeSubmit at the bin-2 level >= A830Governor::ResumeKhz (700000 -> 734000 kHz).
    const uint32_t resumeKhz=dcvs.khz(dcvs.levelAtLeast(A830Governor::ResumeKhz));
    CHECK(resumeKhz==734000);
    const uint64_t asleepBefore=dcvs.stats().levelNs[0],lowBefore=dcvs.stats().levelNs[1];
    gEnv.now+=1*Ms;
    CHECK(power.acquire()==kIOReturnSuccess);
    CHECK(power.phase()==A830PowerActive && dcvs.khz(gOps.lastArgs.level)==resumeKhz && gOps.lastArgs.bus==dcvs.busOf(gOps.lastArgs.level));
    dcvs.noteSubmit();++gOps.lastSubmitted;gOps.retired=gOps.lastSubmitted;
    power.release();
    dcvs.serviceTick(gEnv.now);
    CHECK(dcvs.khz(dcvs.level())==resumeKhz);
    CHECK(dcvs.stats().levelNs[0]==asleepBefore+Ms && dcvs.stats().levelNs[1]==lowBefore);

    // External ceiling lowered during the active resume clamps immediately to 525 MHz.
    adreno830_dcvs_set_ceiling(525000);
    gEnv.now+=1*Ms;
    dcvs.serviceTick(gEnv.now);
    CHECK(dcvs.khz(dcvs.level())==525000);
    adreno830_dcvs_set_ceiling(0);

    // 3. Light 120 Hz workload hands back cleanly from the 734 MHz resume to closed-loop A830Governor (<= 443 MHz / bus <= 4).
    gEnv.now+=100*Ms;
    dcvs.serviceTick(gEnv.now);
    CHECK(dcvs.isIdle() && dcvs.level()==1 && dcvs.bus()==2);
    Desk desk{dcvs};
    const Desk::Load lightScroll={.kcycles=700,.startMs=0.5,.ahead=1};
    desk.run(&lightScroll,5);
    CHECK(dcvs.khz(dcvs.level())>=A830Governor::ResumeKhz);
    desk.run(&lightScroll,1000);
    CHECK(dcvs.khz(dcvs.level())<=443000 && dcvs.bus()<=4 && desk.fps()>119);

    // 4. External ceiling lowered before a slumber wake caps A830WakeSubmit at 525 MHz, even with a stale higher targetLevel_.
    CHECK(power.enterSlumber(A830SlumberFull)==kIOReturnSuccess);
    power.setTarget(dcvs.levelAtLeast(resumeKhz),dcvs.busOf(dcvs.levelAtLeast(resumeKhz)));
    adreno830_dcvs_set_ceiling(525000);
    dcvs.serviceTick(gEnv.now);
    CHECK(power.acquire()==kIOReturnSuccess);
    CHECK(dcvs.khz(gOps.lastArgs.level)==525000 && gOps.lastArgs.bus==dcvs.busOf(gOps.lastArgs.level));
    power.release();
    adreno830_dcvs_set_ceiling(0);

    // 5. Screen wake (A830WakeScreen) wakes at wakeTarget (734 MHz), and a same-tick external ceiling caps it at 525 MHz even with stale targetLevel_.
    CHECK(power.enterSlumber(A830SlumberFull)==kIOReturnSuccess);
    dcvs.serviceTick(gEnv.now);
    CHECK(power.wake(A830WakeScreen)==kIOReturnSuccess);
    CHECK(dcvs.khz(gOps.lastArgs.level)==resumeKhz && gOps.lastArgs.bus==dcvs.busOf(gOps.lastArgs.level));
    {
        resetAll();
        A830PowerState spower;A830Recovery srecovery;A830Dcvs sdcvs;
        A830PowerConfig spc;spc.screenSlumber=A830SlumberCxKeep;spc.screenIdleMs=100;
        CHECK(spower.init(spc,gIo,gPowerEnv,gPowerOps)==kIOReturnSuccess);
        CHECK(srecovery.init(A830RecoveryConfig{},gIo,gPowerEnv,gPowerOps,gRecoveryOps,&spower)==kIOReturnSuccess);
        spower.start(1,2);
        CHECK(sdcvs.init(c,table,gIo,gPowerEnv,gDcvsOps,&spower,&srecovery,&sensors)==kIOReturnSuccess);
        CHECK(sdcvs.start()==kIOReturnSuccess);
        pagani_screen_state=1u;
        sdcvs.serviceTick(gEnv.now);
        gEnv.now+=200*Ms;
        sdcvs.serviceTick(gEnv.now);
        CHECK(spower.phase()==A830PowerSlumber && spower.screenSlept());
        // Stale higher ordinary target + lowered external ceiling + display-on all arriving in the same serviceTick():
        const uint8_t high=sdcvs.levelAtLeast(resumeKhz);
        spower.setTarget(high,sdcvs.busOf(high));
        adreno830_dcvs_set_ceiling(525000);
        pagani_screen_state=2u;
        sdcvs.serviceTick(gEnv.now);
        CHECK(spower.phase()==A830PowerActive && sdcvs.khz(gOps.lastArgs.level)==525000 && gOps.lastArgs.bus==sdcvs.busOf(gOps.lastArgs.level));
        adreno830_dcvs_set_ceiling(0);
        pagani_screen_state=0u;
    }

    // 6. Fixed mode sets wakeTarget to fixedLevel() (distinct from initialLevel and governor resume), and obeys external ceiling.
    resetAll();
    A830PowerState fpower;A830Recovery frecovery;A830Dcvs fdcvs;
    CHECK(fpower.init(pc,gIo,gPowerEnv,gPowerOps)==kIOReturnSuccess);
    CHECK(frecovery.init(A830RecoveryConfig{},gIo,gPowerEnv,gPowerOps,gRecoveryOps,&fpower)==kIOReturnSuccess);
    fpower.start(2,2);
    A830DcvsConfig fc;
    fc.governor=false;fc.fixedLevel=4;fc.acd=true;fc.initialLevel=2;fc.initialBus=2;
    CHECK(fdcvs.init(fc,table,gIo,gPowerEnv,gDcvsOps,&fpower,&frecovery,&sensors)==kIOReturnSuccess);
    CHECK(fdcvs.start()==kIOReturnSuccess);
    fdcvs.serviceTick(gEnv.now);
    CHECK(fpower.enterSlumber(A830SlumberFull)==kIOReturnSuccess);
    fpower.setTarget(2,fdcvs.busOf(2));
    fdcvs.serviceTick(gEnv.now);
    CHECK(fpower.acquire()==kIOReturnSuccess);
    CHECK(gOps.lastArgs.level==4 && gOps.lastArgs.bus==fdcvs.busOf(4));
    fpower.release();
    CHECK(fpower.enterSlumber(A830SlumberFull)==kIOReturnSuccess);
    fpower.setTarget(4,fdcvs.busOf(4));
    adreno830_dcvs_set_ceiling(342000);
    fdcvs.serviceTick(gEnv.now);
    CHECK(fpower.acquire()==kIOReturnSuccess);
    CHECK(fdcvs.khz(gOps.lastArgs.level)==342000 && gOps.lastArgs.bus==fdcvs.busOf(gOps.lastArgs.level));
    fpower.release();
    adreno830_dcvs_set_ceiling(0);
}

int main()
{
    testOppMaxPublication();
    testFullTableAndAcd();
    testVoteFailures();
    testSuspendFailures();
    testSlumberAfterFailure();
    testRecoveryAccounting();
    testSubmitWakeAccounting();
    testThermalVoteRounding();
    testWaitedWork();
    testDisplayedFrames();
    testIdleAndResume();
    testIdleRace();
    testWakeDuringTick();
    testClosedLoopWakeAndCeilings();
    std::printf("PASS: six fused tables to their tops (1100 MHz on bin 2), 342 MHz without ACD, no thermal decision of the DCVS's own, "
                "refused and unanswered votes, suspend failures, slumber after a failure, displayed frames, idle and resume, "
                "closed-loop wake and ceilings\n");
}
