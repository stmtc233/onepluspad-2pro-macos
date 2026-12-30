/* SPDX-License-Identifier: APSL-2.0 */
/* sm8750_pm_level_off: only INVALID_PARAMETERS turns a cpuidle level off; success (a quick return included), DENIED and the other
 * PSCI errors keep it. */
#include <assert.h>
#include <stdio.h>

#include "sm8750_pm_policy.h"

static void
test_linger(void)
{
	uint8_t disabled[4] = {0};
	uint64_t residency[4] = {0, 686, 9144, 10150};
	struct sm8750_pm_pick p = {
		.table = sm8750_pm_states_p, .max = 3, .disabled = disabled, .residency = residency,
		.idle = 255, .cluster_mask = 192, .all_mask = 255,
		.until = 20000, .cluster_until = 20000, .all_until = 20000,
	};
	struct sm8750_pm_hold holds[SM8750_LATENCY_SLOTS] = {{44, false}};
	uint32_t param;
	assert(!sm8750_pm_outside_boot(63, 255, 0));
	assert(sm8750_pm_outside_boot(192, 255, 0));
	assert(!sm8750_pm_outside_boot(192, 255, 7));
	assert(!sm8750_pm_outside_boot(192, 255, 32));
	assert(!sm8750_pm_outside_boot(0, 255, 0));
	assert(!sm8750_pm_outside_boot(192, 192, 0));
	assert(!sm8750_pm_pick_ret(&p, sm8750_pm_limits(holds), true));
	holds[0].boot_only = true;
	assert(!sm8750_pm_pick_ret(&p, sm8750_pm_limits(holds), false));
	assert(sm8750_pm_pick_ret(&p, sm8750_pm_limits(holds), true));
	assert(sm8750_pm_pick_domain(&p, &param) == 1);
	disabled[1] = 1;
	assert(!sm8750_pm_pick_ret(&p, sm8750_pm_limits(holds), true));
	disabled[1] = 0;
	holds[7].us = 129;
	assert(!sm8750_pm_pick_ret(&p, sm8750_pm_limits(holds), true));
	holds[7].us = 130;
	assert(sm8750_pm_pick_ret(&p, sm8750_pm_limits(holds), true));
	holds[0].boot_only = false;
	assert(!sm8750_pm_pick_ret(&p, sm8750_pm_limits(holds), true));
	holds[0].us = holds[7].us = 0;
	assert(sm8750_pm_limits(holds) == UINT64_MAX);
	assert(sm8750_pm_pick_ret(&p, sm8750_pm_limits(holds), true));
	assert(sm8750_pm_pick_domain(&p, &param) == 3);
}

int
main(void)
{
	test_linger();
	assert(sm8750_pm_level_off(-2));
	assert(!sm8750_pm_level_off(0));    /* suspended, or back at once for a pending wakeup */
	assert(!sm8750_pm_level_off(-3));   /* DENIED */
	assert(!sm8750_pm_level_off(-1));   /* NOT_SUPPORTED */
	assert(!sm8750_pm_level_off(-9));   /* INVALID_ADDRESS */
	printf("kernel-cpuidle-level: all tests passed\n");
	return 0;
}
