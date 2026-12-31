/* SPDX-License-Identifier: APSL-2.0 */
/* sm8750_pm_policy.h host tests: level-off rules, periodic IRQ period helpers, boot-cluster mask check, and idle state selection
 * under active periodic IRQ holds. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "sm8750_pm_policy.h"

static struct sm8750_pm_pick
make_pick(const struct sm8750_pm_state *table, const uint64_t *res, const uint8_t *disabled,
    uint32_t cluster_mask, uint32_t period_us, uint32_t system_period_us)
{
	return (struct sm8750_pm_pick){
		.table = table,
		.residency = res,
		.disabled = disabled,
		.max = 3,
		.now = 0,
		.until = 100000,
		.latency_us = UINT32_MAX,
		.period_us = period_us,
		.system_period_us = system_period_us,
		.idle = 0xffu,
		.cluster_mask = cluster_mask,
		.all_mask = 0xffu,
		.cluster_until = 100000,
		.all_until = 100000,
	};
}

static void
test_period_helpers(void)
{
	uint32_t slots[SM8750_PERIOD_SLOTS] = { 0 };
	assert(sm8750_pm_min_period(slots) == UINT32_MAX);

	slots[0] = 16666; /* 60 Hz */
	assert(sm8750_pm_min_period(slots) == 16666);

	slots[3] = 8333;  /* 120 Hz */
	slots[7] = 11111; /* 90 Hz */
	assert(sm8750_pm_min_period(slots) == 8333);

	slots[2] = 6944;  /* 144 Hz */
	assert(sm8750_pm_min_period(slots) == 6944);

	slots[2] = 0;     /* release 144 Hz -> restores 120 Hz */
	assert(sm8750_pm_min_period(slots) == 8333);

	slots[3] = 0;     /* release 120 Hz -> restores 90 Hz */
	assert(sm8750_pm_min_period(slots) == 11111);

	slots[7] = 0;     /* release 90 Hz -> restores 60 Hz */
	assert(sm8750_pm_min_period(slots) == 16666);

	slots[0] = 0;     /* release all -> UINT32_MAX */
	assert(sm8750_pm_min_period(slots) == UINT32_MAX);

	assert(!sm8750_pm_outside_boot(0x3fu, 0u));
	assert(!sm8750_pm_outside_boot(0xc0u, 0u));
	assert(!sm8750_pm_outside_boot(0x3fu, 0x01u));
	assert(sm8750_pm_outside_boot(0xc0u, 0x01u));
	assert(!sm8750_pm_outside_boot(0xc0u, 0x40u));
	assert(sm8750_pm_outside_boot(0x3fu, 0x40u));
}

static void
test_period_caps(void)
{
	const uint64_t res_e[SM8750_PM_LEVELS] = { 0, 560, 9144, 10150 };
	const uint64_t res_p[SM8750_PM_LEVELS] = { 0, 686, 9144, 10150 };
	const uint8_t disabled[SM8750_PM_LEVELS] = { 0 };
	const uint32_t c0 = 0x3fu, c1 = 0xc0u;
	uint32_t param = 0;

	/* 120 Hz (8333 us) and 144 Hz (6944 us): c0 -> ret (1), c1 -> cl5 (2), ss3 blocked system-wide. */
	const uint32_t fast[] = { 8333u, 6944u };
	for (size_t i = 0; i < sizeof(fast) / sizeof(fast[0]); i++) {
		struct sm8750_pm_pick p0 = make_pick(sm8750_pm_states_e, res_e, disabled, c0, fast[i], fast[i]);
		assert(sm8750_pm_pick_cpu(&p0) == 1);
		assert(sm8750_pm_pick_domain(&p0, &param) == 1);
		assert(param == sm8750_pm_states_e[1].param);

		struct sm8750_pm_pick p1 = make_pick(sm8750_pm_states_p, res_p, disabled, c1, UINT32_MAX, fast[i]);
		assert(sm8750_pm_pick_cpu(&p1) == 1);
		assert(sm8750_pm_pick_domain(&p1, &param) == 2);
		assert(param == sm8750_pm_states_p[2].param);
	}

	/* 90 Hz (11111 us) and 60 Hz (16666 us): c0 enters cl5 (2) and ss3 (3). */
	const uint32_t slow[] = { 11111u, 16666u };
	for (size_t i = 0; i < sizeof(slow) / sizeof(slow[0]); i++) {
		struct sm8750_pm_pick p0 = make_pick(sm8750_pm_states_e, res_e, disabled, c0, slow[i], slow[i]);
		assert(sm8750_pm_pick_cpu(&p0) == 1);
		assert(sm8750_pm_pick_domain(&p0, &param) == 3);
		assert(param == sm8750_pm_states_e[3].param);
	}

	/* Ultra-short period (400 us < 560 us): c0 stays in WFI (0), c1 enters ret (1) and cl5 (2). */
	struct sm8750_pm_pick short0 = make_pick(sm8750_pm_states_e, res_e, disabled, c0, 400u, 400u);
	assert(sm8750_pm_pick_cpu(&short0) == 0);
	struct sm8750_pm_pick short1 = make_pick(sm8750_pm_states_p, res_p, disabled, c1, UINT32_MAX, 400u);
	assert(sm8750_pm_pick_cpu(&short1) == 1);
	assert(sm8750_pm_pick_domain(&short1, &param) == 2);
	assert(param == sm8750_pm_states_p[2].param);

	/* Exact residency boundaries (<= allowed, -1 rejected). */
	struct sm8750_pm_pick b1_ok = make_pick(sm8750_pm_states_e, res_e, disabled, c0, 560u, 560u);
	assert(sm8750_pm_pick_cpu(&b1_ok) == 1);
	struct sm8750_pm_pick b1_no = make_pick(sm8750_pm_states_e, res_e, disabled, c0, 559u, 559u);
	assert(sm8750_pm_pick_cpu(&b1_no) == 0);

	struct sm8750_pm_pick bp1_ok = make_pick(sm8750_pm_states_p, res_p, disabled, c1, 686u, 686u);
	assert(sm8750_pm_pick_cpu(&bp1_ok) == 1);
	struct sm8750_pm_pick bp1_no = make_pick(sm8750_pm_states_p, res_p, disabled, c1, 685u, 685u);
	assert(sm8750_pm_pick_cpu(&bp1_no) == 0);

	struct sm8750_pm_pick b2_ok = make_pick(sm8750_pm_states_e, res_e, disabled, c0, 9144u, 9144u);
	assert(sm8750_pm_pick_domain(&b2_ok, &param) == 2);
	struct sm8750_pm_pick b2_no = make_pick(sm8750_pm_states_e, res_e, disabled, c0, 9143u, 9143u);
	assert(sm8750_pm_pick_domain(&b2_no, &param) == 1);

	struct sm8750_pm_pick b3_ok = make_pick(sm8750_pm_states_e, res_e, disabled, c0, 10150u, 10150u);
	assert(sm8750_pm_pick_domain(&b3_ok, &param) == 3);
	/* Non-boot cluster has period_us == UINT32_MAX, so ss3 must still be blocked by system_period_us. */
	struct sm8750_pm_pick b3_no = make_pick(sm8750_pm_states_p, res_p, disabled, c1, UINT32_MAX, 10149u);
	assert(sm8750_pm_pick_domain(&b3_no, &param) == 2);
}

int
main(void)
{
	assert(sm8750_pm_level_off(-2));
	assert(!sm8750_pm_level_off(0));    /* suspended, or back at once for a pending wakeup */
	assert(!sm8750_pm_level_off(-3));   /* DENIED */
	assert(!sm8750_pm_level_off(-1));   /* NOT_SUPPORTED */
	assert(!sm8750_pm_level_off(-9));   /* INVALID_ADDRESS */
	test_period_helpers();
	test_period_caps();
	printf("kernel-cpuidle-level: all tests passed\n");
	return 0;
}
