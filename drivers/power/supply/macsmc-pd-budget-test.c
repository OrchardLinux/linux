// SPDX-License-Identifier: GPL-2.0-only
/* Synthetic snapshots for the macsmc Lightning input budget. */

#include <kunit/test.h>
#include <linux/array_size.h>
#include <linux/module.h>
#include <linux/usb/pd.h>

#include "macsmc-pd-budget.h"

struct budget_case {
	struct ccg2_events events;
	struct ccg2_menu menu;
	struct macsmc_pd_budget_input input;
};

static const struct budget_case ready = {
	.events = {
		.generation = 3, .count = 1, .selected = true,
	},
	.menu = {
		.pdo = { PDO_FIXED(5000, 2550, PDO_FIXED_DUAL_ROLE | PDO_FIXED_USB_COMM |
				   PDO_FIXED_DATA_SWAP) },
		.profile = { { cpu_to_le16(5000), cpu_to_le16(2550) } },
		.online = 1, .controller = 0x02000207, .status = 0x00020001,
		.type = 2, .count = 1,
	},
	.input = {
		.opt_in = true, .route_verified = true, .ack_verified = true,
		.charging = true, .health_good = true, .soc = 50, .temp = 250,
		.status = 0xa3, .ack_before = 0xfc, .generation = 3, .samples = 8,
		.chis = 1, .d1ar = 1000, .d1ir = 1000, .chi1 = 1000,
		.d1vr = 5000, .d1sm = 5000,
		.vq0u = { 5ULL << 16, 5ULL << 16 }, .iq0u = 1ULL << 16,
	},
};

static u32 proposal(const struct budget_case *c)
{
	return macsmc_pd_budget_ma(&c->events, &c->menu, &c->input);
}

static bool refresh(const struct budget_case *c)
{
	return macsmc_pd_budget_refresh(&c->events, &c->menu, &c->input);
}

static void set_active(struct budget_case *c)
{
	c->input.d1ar = 2400;
	c->input.d1ir = 2400;
	c->input.chi1 = 2400;
}

static void budget_load_test(struct kunit *test)
{
	struct budget_case c = ready;

	c.input.iq0u = 5ULL << 14; /* 1.25 A in Q48.16 */
	KUNIT_EXPECT_EQ(test, proposal(&c), 2400U);
	KUNIT_EXPECT_FALSE(test, refresh(&c));
	c.input.iq0u++;
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);

	set_active(&c);
	c.input.iq0u = (2400ULL << 16) / 1000;
	KUNIT_EXPECT_TRUE(test, refresh(&c));
	c.input.iq0u++;
	KUNIT_EXPECT_FALSE(test, refresh(&c));
	c.input.iq0u = 0;
	KUNIT_EXPECT_FALSE(test, refresh(&c));
	c.input.iq0u = ready.input.iq0u;
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
	c.input.chi1 = 1000;
	KUNIT_EXPECT_FALSE(test, refresh(&c));
}

static void budget_battery_test(struct kunit *test)
{
	static const struct {
		int soc;
		int temp;
		bool allowed;
	} limits[] = {
		{ 10, 150, true }, { 79, 349, true },
		{ 9, 250, false }, { 80, 250, false },
		{ 50, 149, false }, { 50, 350, false },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(limits); i++) {
		u32 expected = limits[i].allowed ? 2400U : 0U;
		struct budget_case c = ready;

		c.input.soc = limits[i].soc;
		c.input.temp = limits[i].temp;
		KUNIT_EXPECT_EQ_MSG(test, proposal(&c), expected, "start case %u", i);
		set_active(&c);
		KUNIT_EXPECT_EQ_MSG(test, refresh(&c), limits[i].allowed, "refresh case %u", i);
	}
}

static void budget_voltage_test(struct kunit *test)
{
	struct budget_case c = ready;

	c.input.vq0u[0] = (4750ULL << 16) / 1000;
	c.input.vq0u[1] = (5250ULL << 16) / 1000;
	KUNIT_EXPECT_EQ(test, proposal(&c), 2400U);
	c.input.vq0u[0] = (4725ULL << 16) / 1000;
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
	c.input.vq0u[0] = ready.input.vq0u[0];
	c.input.vq0u[1] = (5275ULL << 16) / 1000;
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
	set_active(&c);
	KUNIT_EXPECT_FALSE(test, refresh(&c));
	c.input.vq0u[1] = 0;
	KUNIT_EXPECT_FALSE(test, refresh(&c));
}

static void budget_stale_test(struct kunit *test)
{
	struct budget_case c = ready;

	/* A repeated selection still matches the menu, but invalidates the ACK. */
	ccg2_notify(&c.events, 0x71040900);
	KUNIT_ASSERT_TRUE(test, ccg2_matches(&c.events, &c.menu));
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
	set_active(&c);
	KUNIT_EXPECT_FALSE(test, refresh(&c));

	c = ready;
	c.menu.status = 0x00010001; /* Request pending */
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
	c = ready;
	c.menu.pdo[0] |= PDO_FIXED_EXTPOWER;
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
	c = ready;
	/* The generic decoder rounds down to 10 mA, the budget needs an exact match. */
	c.menu.profile[0].ma = cpu_to_le16(2551);
	KUNIT_ASSERT_TRUE(test, ccg2_matches(&c.events, &c.menu));
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
}

static void budget_conflict_test(struct kunit *test)
{
	struct budget_case c = ready;

	c.input.host_ma = 500;
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
	c.input.host_ma = 0;
	c.input.source_ma = 1500;
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
	set_active(&c);
	KUNIT_EXPECT_FALSE(test, refresh(&c));
	c.input.source_ma = 0;
	c.input.host_ma = 500;
	KUNIT_EXPECT_FALSE(test, refresh(&c));
}

static void budget_guard_test(struct kunit *test)
{
	struct budget_case c = ready;

	c.input.opt_in = false;
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
	c = ready;
	c.input.ack_verified = false;
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
	c = ready;
	c.input.ack_after = 0xfc;
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
	c = ready;
	c.input.samples = 7;
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
	c = ready;
	c.input.ch0r = 0x10;
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);
	c = ready;
	c.input.d1sm = 9000;
	KUNIT_EXPECT_EQ(test, proposal(&c), 0U);

	c = ready;
	set_active(&c);
	c.input.route_verified = false;
	KUNIT_EXPECT_FALSE(test, refresh(&c));
	c.input.route_verified = true;
	c.input.charging = false;
	KUNIT_EXPECT_FALSE(test, refresh(&c));
	c.input.charging = true;
	c.input.health_good = false;
	KUNIT_EXPECT_FALSE(test, refresh(&c));
}

static struct kunit_case budget_cases[] = {
	KUNIT_CASE(budget_load_test),
	KUNIT_CASE(budget_battery_test),
	KUNIT_CASE(budget_voltage_test),
	KUNIT_CASE(budget_stale_test),
	KUNIT_CASE(budget_conflict_test),
	KUNIT_CASE(budget_guard_test),
	{}
};

static struct kunit_suite budget_suite = {
	.name = "macsmc-pd-budget",
	.test_cases = budget_cases,
};
kunit_test_suite(budget_suite);

MODULE_DESCRIPTION("KUnit tests for macsmc Lightning PD input budgets");
MODULE_LICENSE("GPL");
